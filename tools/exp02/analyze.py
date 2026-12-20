#!/usr/bin/env python3
"""Read-only EXP-02 diagnostics.

The input window and targets come from the frozen workorder. Data stay on
Gazebo's G axis in seconds. Result codes refer to real Nav2 goal UUIDs and
release times are requests from the workorder, not measured departures.

summary.json preserves sampling coverage, calibration, independent ROS and
native contacts, geometric metrics, and the scope of each conclusion.
Positive contact reports remain evidence when coverage is partial. A missing
file or evidence channel cannot support a zero-risk or zero-deadlock claim.
Run with --help for input paths and diagnostic parameters.
"""

import argparse
from collections import Counter, defaultdict
import csv
from itertools import combinations, permutations
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


NANO = 1_000_000_000
STATUS = {1: "accepted", 2: "executing", 3: "canceling",
          4: "succeeded", 5: "canceled", 6: "aborted"}
TERMINAL = {"succeeded", "canceled", "aborted"}
CENTER_ALERT_M = 0.30
ROUTE_ADMISSION_M = 0.55
NATIVE_STAMP_FORMAT = "sim_ns_lines_v1"


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def jsonl(path):
    if path.is_file():
        with path.open() as stream:
            for number, line in enumerate(stream, 1):
                if line.strip():
                    try:
                        yield json.loads(line)
                    except json.JSONDecodeError as exc:
                        raise ValueError(f"{path}:{number}: {exc}") from exc


def seconds(ns):
    return ns / NANO if ns is not None else None


def angle(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def transform(points, xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + xy


def footprint(sdf):
    """Base collision projection offset from the Gazebo model reference."""
    model = ET.parse(sdf).getroot().find("model")
    if model is None:
        raise ValueError(f"{sdf}: missing direct SDF model")
    for link in model.findall("link"):
        collision = link.find("collision[@name='base_collision']")
        if collision is not None:
            length, width, _ = map(float, collision.findtext("geometry/box/size").split())
            corners = np.array([[-length, -width], [length, -width],
                                [length, width], [-length, width]]) / 2
            for obj in (collision, link):
                pose = obj.find("pose")
                if pose is not None:
                    x, y, _, roll, pitch, yaw = map(float, pose.text.split())
                    if roll or pitch or pose.get("relative_to"):
                        raise ValueError(f"{sdf}: base box requires a planar parent-relative pose")
                    corners = transform(corners, [x, y], yaw)
            contacts = {
                s.findtext("contact/collision"): float(s.findtext("update_rate"))
                for s in link.findall("sensor[@type='contact']")
                if s.findtext("update_rate")
            }
            return corners, contacts
    raise ValueError(f"{sdf}: missing base_collision")


def edges(poly):
    return np.roll(poly, -1, axis=-2) - poly


def point_to_edges(points, polygon):
    vector = edges(polygon)
    offset = points[..., :, None, :] - polygon[..., None, :, :]
    frac = np.clip(np.sum(offset * vector[..., None, :, :], axis=-1)
                   / np.sum(vector ** 2, axis=-1)[..., None, :], 0.0, 1.0)
    residual = offset - frac[..., None] * vector[..., None, :, :]
    return np.min(np.linalg.norm(residual, axis=-1), axis=(-1, -2))


def signed_clearance(a, b):
    """Euclidean gap if separate, negative minimum translation if overlapping."""
    a, b = np.broadcast_arrays(a, b)
    axes = np.concatenate((edges(a), edges(b)), axis=-2)[..., ::-1].copy()
    axes[..., 0] *= -1
    axes /= np.linalg.norm(axes, axis=-1, keepdims=True)
    pa = a @ np.swapaxes(axes, -1, -2)
    pb = b @ np.swapaxes(axes, -1, -2)
    axis_gap = np.maximum(pa.min(axis=-2) - pb.max(axis=-2),
                          pb.min(axis=-2) - pa.max(axis=-2)).max(axis=-1)
    separation = np.minimum(point_to_edges(a, b), point_to_edges(b, a))
    return np.where(axis_gap > 0, separation, axis_gap)


def time_tag(row, max_clock_age):
    """Choose stamped sim time when consistent with a nearby /clock receipt."""
    latest = seconds(row.get("clock_sim_ns"))
    source = seconds(row.get("source_sim_ns"))
    if latest is None:
        return None
    clock_age = seconds(row["rx_mono_ns"] - row["clock_rx_mono_ns"])
    if not 0 <= clock_age <= max_clock_age:
        return None
    if source and abs(source - latest) > max_clock_age:
        return None
    return source or latest


def timed_observer(path, max_clock_age, include_cmd_vel=False, *, contact_clock_step_ns=None):
    """Return observed measurements, keeping same-frame model poses together."""
    if contact_clock_step_ns is not None and contact_clock_step_ns != 10_000_000:
        raise ValueError("Contact alignment requires the original 10 ms simulation clock")
    streams = defaultdict(list)
    clock = []
    previous_clock = None
    pending_contacts = []
    unaligned = Counter()
    finished = None
    kinds = {"model_states", "contacts", "plan", "local_plan", "status", "feedback", "tf_static"}
    if include_cmd_vel:
        kinds.add("cmd_vel")
    for row in jsonl(path):
        kind = row["kind"]
        if kind == "clock":
            # A decision barrier may hold /clock longer than the wall-age
            # limit. Keep only real stamped frames bracketed by one clock tick.
            if (pending_contacts and row["seq"] == previous_clock["seq"] + 1
                    and row["sim_ns"] - previous_clock["sim_ns"] == contact_clock_step_ns):
                for contact in pending_contacts:
                    stamp = contact["source_sim_ns"]
                    rx = contact["rx_mono_ns"]
                    if (previous_clock["sim_ns"] <= stamp <= row["sim_ns"]
                            and previous_clock["rx_mono_ns"] < rx < row["rx_mono_ns"]
                            and seconds(row["rx_mono_ns"] - rx) <= min(.5, max_clock_age)):
                        streams["contacts"].append(dict(contact, g=seconds(stamp), clock_bracketed=True))
                        unaligned["contacts", contact["robot"]] -= 1
            pending_contacts.clear()
            previous_clock = row
            clock.append(seconds(row["sim_ns"]))
        elif kind == "observer_end":
            finished = row
        elif kind in kinds:
            if kind == "tf_static":
                streams[kind].append(row)
                continue
            t = time_tag(row, max_clock_age)
            if t is None:
                unaligned[(kind, row.get("robot"))] += 1
                if (contact_clock_step_ns is not None and kind == "contacts"
                        and row.get("source_sim_ns") and previous_clock is not None
                        and row["clock_sim_ns"] == previous_clock["sim_ns"]
                        and row["clock_rx_mono_ns"] == previous_clock["rx_mono_ns"]):
                    pending_contacts.append(row)
            else:
                streams[kind].append(dict(row, g=t))
    if any(b < a for a, b in zip(clock, clock[1:])):
        raise ValueError(f"{path}: /clock regressed; provide one Gazebo epoch")
    for kind in streams.keys() - {"tf_static"}:
        streams[kind].sort(key=lambda row: (row["g"], row["rx_mono_ns"]))
    return streams, clock, [{"kind": kind, "robot": robot, "count": n}
                            for (kind, robot), n in unaligned.items() if n], finished


def span(times, start, end, max_gap):
    """Measured intervals exclude large gaps, including missing window edges."""
    ts = np.unique(times)
    edges = np.r_[start, ts, end]
    missing = [(float(a), float(b)) for a, b in zip(edges, edges[1:]) if b - a > max_gap]
    sampled = sum(b - a for a, b in zip(ts, ts[1:]) if b - a <= max_gap)
    return dict(unique_sim_samples=len(ts), observed_sim_s=sampled,
                first_g=float(ts[0]) if len(ts) else None,
                last_g=float(ts[-1]) if len(ts) else None,
                max_gap_sim_s=float(max(np.diff(edges), default=0)),
                missing_intervals_g=missing)


def under_threshold(times, values, threshold, max_gap):
    """Use linear interpolation only between contiguous observed samples."""
    episodes = []
    for i, (t0, t1) in enumerate(zip(times, times[1:])):
        if t1 - t0 > max_gap:
            continue
        p, q = values[i:i+2]
        if min(p, q) >= threshold:
            continue
        lo, hi = t0, t1
        if p >= threshold or q >= threshold:
            crossing = t0 + (t1 - t0) * (threshold - p) / (q - p)
            if p < threshold:
                hi = crossing
            else:
                lo = crossing
        if episodes and lo == episodes[-1][1] and p < threshold:
            episodes[-1][1] = hi
        else:
            episodes.append([lo, hi])
    isolated = [float(t) for t, val in zip(times, values)
                if val < threshold and not any(lo <= t <= hi for lo, hi in episodes)]
    return dict(threshold_m=threshold, duration_sim_s=sum(hi - lo for lo, hi in episodes),
                interval_count=len(episodes), intervals_g=episodes, isolated_samples_g=isolated)


def model_samples(rows, start, end, robots):
    result = {r: {} for r in robots}
    shared = {pair: {} for pair in combinations(robots, 2)}
    for row in rows:
        t = row["g"]
        if not start <= t <= end:
            continue
        poses = {r: (*state["position"][:2], angle(state["orientation"]))
                 for r, state in row["models"].items() if r in result
                 and None not in (*state["position"][:2], *state["orientation"])}
        for robot, pose in poses.items():
            result[robot][t] = pose
        for pair, entries in shared.items():
            if all(r in poses for r in pair):
                entries[t] = tuple(poses[r] for r in pair)
    return result, shared


def poly_batch(model_poses, corners):
    yaw = model_poses[:, 2, None]
    c, s = np.cos(yaw), np.sin(yaw)
    x, y = corners.T
    return np.stack((c * x - s * y, s * x + c * y), axis=-1) + model_poses[:, None, :2]


def geometry(models, shared, corners, start, end, max_gap, footprint_risk):
    pair_metrics = {}
    curves = {}
    for pair, samples in shared.items():
        t = np.array(sorted(samples))
        key = "/".join(pair)
        coverage = span(t, start, end, max_gap)
        if not len(t):
            pair_metrics[key] = {"model_coverage": coverage, "metrics": None}
            continue
        a, b = np.array([samples[k] for k in t]).transpose(1, 0, 2)
        center = np.linalg.norm(a[:, :2] - b[:, :2], axis=1)
        clear = signed_clearance(poly_batch(a, corners), poly_batch(b, corners)) if corners is not None else None
        pair_metrics[key] = dict(
            model_coverage=coverage,
            minimum_center_distance_m=float(min(center)),
            minimum_center_distance_g=float(t[center.argmin()]),
            minimum_base_clearance_m=float(min(clear)) if clear is not None else None,
            minimum_base_clearance_g=float(t[clear.argmin()]) if clear is not None else None,
            center_alert=under_threshold(t, center, CENTER_ALERT_M, max_gap),
            base_overlap=under_threshold(t, clear, 0.0, max_gap) if clear is not None else None,
            base_proximity=under_threshold(t, clear, footprint_risk, max_gap)
            if footprint_risk is not None and clear is not None else None)
        curves[key] = (t, center, clear)
    motion = {}
    for robot, samples in models.items():
        t = np.array(sorted(samples))
        coverage = span(t, start, end, max_gap)
        if not len(t):
            motion[robot] = {"model_coverage": coverage, "metrics": None}
            continue
        xy = np.array([samples[k][:2] for k in t])
        distances = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        displacement = np.linalg.norm(xy - xy[0], axis=1)
        motion[robot] = dict(model_coverage=coverage,
                             measured_path_length_m=float(sum(distances[np.diff(t) <= max_gap])),
                             first_last_displacement_m=float(displacement[-1]),
                             max_displacement_from_first_m=float(max(displacement)))
    return pair_metrics, motion, curves


def contact_summary(rows, start, end, robots, rate, max_gap, merge_gap, calibrated):
    unique = defaultdict(set)
    coverage = {}
    by_robot = defaultdict(list)
    for row in rows:
        if not start <= row["g"] <= end:
            continue
        g = row["g"]
        by_robot[row["robot"]].append(row)
        for state in row["states"]:
            key = tuple(sorted((state["collision1_name"], state["collision2_name"])))
            unique[key].add((g, row["robot"]))
    for robot in robots:
        entries = by_robot[robot]
        coverage[robot] = span([r["g"] for r in entries], start, end, max_gap)
        coverage[robot].update(wire_messages=len(entries),
                               empty_messages=sum(not r["states"] for r in entries),
                               expected_rate_hz=rate)
        seq = {r["seq"] for r in entries}
        coverage[robot]["sequence_discontinuities"] = max(seq) - min(seq) + 1 - len(seq) if seq else 0
    events = contact_episodes(unique, robots, merge_gap)
    models = model_contact_episodes(events, merge_gap)
    counts = dict(Counter(evt["kind"] for evt in events))
    full = all(c["unique_sim_samples"] >= 2 and not c["missing_intervals_g"]
               and not c["sequence_discontinuities"] for c in coverage.values())
    return dict(events=events, observed_event_counts=counts, topic_coverage=coverage,
                model_events=models, model_event_counts=dict(Counter(e["kind"] for e in models)),
                calibrated=calibrated,
                qualified_negative_for_monitored_stream=bool(full and calibrated),
                all_links_monitored=False,
                limitation="Legacy bumper monitors base_collision. Report spans are lower bounds. "
                           "No observed event cannot exclude other-link or between-sample contacts.")


def contact_episodes(unique, robots, merge_gap):
    events = []
    for parts, observations in sorted(unique.items()):
        names = [part.split("::") for part in parts]
        matched = [next((name for name in p if name in robots), None) for p in names]
        models = sorted(robot or components[0] for robot, components in zip(matched, names))
        if len(set(matched) - {None}) == 2:
            kind = "robot_robot"
        elif matched[0] and matched[0] == matched[1]:
            kind = "self"
        elif any(matched):
            other = names[matched.index(None)]
            kind = ("ground" if "ground_plane" in other
                    else "robot_environment")
        else:
            kind = "unidentified"
        for g, reporter in sorted(observations, key=lambda obs: obs[0]):
            if events and events[-1]["parts"] == parts and g - events[-1]["last_g"] <= merge_gap:
                evt = events[-1]
                evt["last_g"] = g
                evt["reporters"].add(reporter)
                evt["distinct_report_times"].add(g)
                evt["source_topic_times"] += 1
            else:
                events.append(dict(parts=parts, robots=sorted(set(matched) - {None}), kind=kind,
                                   models=models,
                                   first_g=g, last_g=g, reporters={reporter},
                                   distinct_report_times={g}, source_topic_times=1))
    for evt in events:
        evt["observed_span_sim_s"] = evt["last_g"] - evt["first_g"]
        evt["reporters"] = sorted(evt["reporters"], key=str)
        evt["distinct_report_times"] = len(evt["distinct_report_times"])
    return events


def model_contact_episodes(part_episodes, merge_gap):
    grouped = defaultdict(list)
    for event in part_episodes:
        grouped[event["kind"], tuple(event["models"])].append(event)
    episodes = []
    for (kind, models), events in grouped.items():
        for evt in sorted(events, key=lambda e: e["first_g"]):
            if (episodes and episodes[-1]["models"] == models and episodes[-1]["kind"] == kind
                    and evt["first_g"] - episodes[-1]["last_g"] <= merge_gap):
                episode = episodes[-1]
                episode["last_g"] = max(episode["last_g"], evt["last_g"])
                episode["part_pairs"].append(evt["parts"])
            else:
                episodes.append(dict(kind=kind, models=models, first_g=evt["first_g"],
                                     last_g=evt["last_g"], part_pairs=[evt["parts"]]))
    for e in episodes:
        e["observed_span_sim_s"] = e["last_g"] - e["first_g"]
        e["part_pairs"] = sorted(set(e["part_pairs"]))
    return sorted(episodes, key=lambda e: e["first_g"])


def native_stamp_coverage(path, final, start, end, max_gap):
    """Read a complete packet-order trace before interpreting source-time coverage."""
    evidence = dict(path=str(path), file_present=path.is_file(), complete=False, coverage=None)
    if not evidence["file_present"]:
        return dict(evidence, error="missing_stamp_trace")
    if not final:
        return dict(evidence, error="missing_native_end")
    stamps = []
    size = 0
    with path.open("rb") as stream:
        for line in stream:
            size += len(line)
            if not line.endswith(b"\n") or not line[:-1].isdigit():
                return dict(evidence, error="invalid_stamp_line", line=len(stamps) + 1)
            stamps.append(int(line[:-1]))
    evidence.update(stamp_count=len(stamps), expected_packet_count=final.get("packets"),
                    declared_stamp_count=final.get("stamp_trace_lines"), size_bytes=size)
    if len(stamps) != final.get("packets") or len(stamps) != final.get("stamp_trace_lines"):
        return dict(evidence, error="stamp_packet_count_mismatch")
    if final.get("stamp_trace_complete") is not True:
        return dict(evidence, error="stamp_trace_not_finalized")
    if stamps and (stamps[0] != final.get("first_sim_ns") or stamps[-1] != final.get("last_sim_ns")):
        return dict(evidence, error="stamp_endpoints_mismatch")

    begin_ns, end_ns, max_gap_ns = (round(v * NANO) for v in (start, end, max_gap))
    in_window = [t for t in stamps if begin_ns <= t <= end_ns]
    ticks = sorted(set(in_window))
    bounds = [begin_ns, *ticks, end_ns]
    edges = list(zip(bounds, bounds[1:]))
    sample_gaps = [b - a for a, b in zip(ticks, ticks[1:])]
    missing = [(seconds(a), seconds(b)) for a, b in edges if b - a > max_gap_ns]
    evidence.update(
        complete=True, error=None,
        duplicate_source_packets=len(stamps) - len(set(stamps)),
        adjacent_source_regressions=sum(b < a for a, b in zip(stamps, stamps[1:])),
        coverage=dict(packet_count=len(in_window), unique_source_ticks=len(ticks),
                      duplicate_source_packets=len(in_window) - len(ticks),
                      adjacent_source_regressions=sum(b < a for a, b in zip(in_window, in_window[1:])),
                      first_g=seconds(ticks[0]) if ticks else None,
                      last_g=seconds(ticks[-1]) if ticks else None,
                      max_interpacket_gap_ns=max(sample_gaps, default=None),
                      max_window_gap_ns=max(b - a for a, b in edges),
                      elapsed_observed_sim_s=seconds(sum(g for g in sample_gaps if g <= max_gap_ns)),
                      missing_intervals_g=missing,
                      window_covered=len(ticks) >= 2 and not missing))
    return evidence


def native_contact_summary(path, start, end, robots, calibration, merge_gap, max_gap):
    """Read retained Classic physics contacts and bounded whole-stream witnesses."""
    controls = {}
    unique = defaultdict(set)
    retained = 0
    for row in jsonl(path):
        kind = row.get("kind")
        if kind in {"native_waiting", "native_topic_advertised",
                    "native_ready", "native_coverage", "native_end"}:
            controls[kind] = row
        if row.get("stream") != "gazebo_physics_contacts":
            continue
        packet = row["gazebo"]
        stamp = row.get("source_sim_ns")
        if stamp is None:
            stamp = packet["time"].get("sec", 0) * NANO + packet["time"].get("nsec", 0)
        g = seconds(stamp)
        if start <= g <= end:
            for state in packet.get("contact", ()):
                parts = tuple(sorted((state["collision1"], state["collision2"])))
                unique[parts].add((g, "native"))
                retained += 1
    final = controls.get("native_end", {})
    last = final or controls.get("native_coverage", {})
    first_g = seconds(last.get("first_sim_ns"))
    last_g = seconds(last.get("last_sim_ns"))
    gap = seconds(last.get("max_sim_gap_ns"))
    full = bool(controls.get("native_ready") and final and final.get("packets", 0) >= 2
                and first_g is not None and last_g is not None and gap is not None
                and first_g <= start + max_gap and last_g >= end - max_gap and gap <= max_gap
                and last.get("serialization_errors") == 0
                and last.get("nonincreasing_sim_packets") == 0)
    stamps_path = path.with_name(path.name + ".stamps")
    waiting = controls.get("native_waiting", {})
    stamp_format = waiting.get("stamp_trace_format")
    extra = {}
    if stamp_format is not None or stamps_path.is_file() or "stamp_trace_complete" in final:
        if stamp_format not in (None, NATIVE_STAMP_FORMAT):
            stamps = dict(path=str(stamps_path), complete=False, coverage=None, error="unsupported_stamp_format")
        elif waiting.get("stamp_trace_file", stamps_path.name) != stamps_path.name:
            stamps = dict(path=str(stamps_path), complete=False, coverage=None, error="stamp_file_name_mismatch")
        else:
            stamps = native_stamp_coverage(stamps_path, final, start, end, max_gap)
        advertised = controls.get("native_topic_advertised", {})
        ready = controls.get("native_ready", {})
        extra = dict(stamp_trace=dict(format=stamp_format or NATIVE_STAMP_FORMAT, **stamps),
                     startup_topic=dict(world=waiting.get("world"), topic=advertised.get("topic"),
                                        advertised_mono_ns=advertised.get("arrival_monotonic_ns"),
                                        first_packet_mono_ns=ready.get("arrival_monotonic_ns")))
        full = bool(ready and final.get("serialization_errors") == 0
                    and stamps["complete"] and stamps["coverage"]["window_covered"])
    backend = waiting.get("backend", "gazebo-transport")
    if backend == "gazebo-contact-manager-v1":
        full = bool(full and final.get("reason") == "world_plugin_closed"
                    and not final["nonincreasing_sim_packets"]
                    and final["floor_pairs"] > 0)
    verified = (calibration["chassis_and_separation_validated"]
                and calibration.get("wheel_only_miss_validated", False))
    events = contact_episodes(unique, robots, merge_gap)
    counts = dict(Counter(evt["kind"] for evt in events))
    models = model_contact_episodes(events, merge_gap)
    model_counts = dict(Counter(evt["kind"] for evt in models))
    return dict(path=str(path), file_present=path.is_file(), backend=backend,
                events=events, observed_event_counts=counts if path.is_file() else None,
                model_events=models, model_event_counts=model_counts if path.is_file() else None,
                observed_non_ground_episodes=sum(v for k, v in model_counts.items() if k != "ground")
                if path.is_file() else None, retained_pair_records_in_window=retained,
                witness=last or None, closed_witness=bool(final),
                whole_stream_window_coverage=full, calibration_for_stream=verified,
                eligible_for_native_stream_comparison=full and verified,
                scope=f"Gazebo Classic {backend}. Native live recorder omits "
                      "known ground support pairs. Physics engine contacts, subscriber coverage "
                      "and 3D robot shapes are separate from ROS base-only bumper reports. "
                      "Positive recorded pairs remain evidence in a partial window.", **extra)


def task_outcomes(workorder, runtime, streams, guards, start, end, started):
    exploration = workorder.get("mode") == "exploration"
    by_owner = defaultdict(list)
    by_goal = defaultdict(list)
    by_uuid = defaultdict(list)
    for row in runtime:
        if row.get("token") is not None:
            by_owner[row["robot"], row["token"]].append(row)
        if row.get("goal_id") is not None and row["kind"] != "exp02_nav2_plan":
            by_goal[row["goal_id"]].append(row)
    for row in streams["status"]:
        for state in row["statuses"]:
            by_uuid[row["robot"], state["goal_id"]].append(dict(state, g=row["g"]))
    for row in streams["feedback"]:
        if start <= row["g"] <= end:
            by_uuid[row["robot"], row["goal_id"]].append(dict(row, feedback=True))

    planned = [(g.get("goal_id", str(i)), g["robot"], [g["x"], g["y"]], g["release_g"], None)
               for i, g in enumerate(workorder.get("goals", ()), 1)]
    if exploration:
        requests = {}
        for row in runtime:
            if row["kind"] == "rl_actual_nav2_goal_request" and start <= row["sim"] <= end:
                requests.setdefault((row["robot"], row["request_uuid"]), row)
        planned = [(None, r["robot"], r.get("merge_map_target"), None, r) for r in requests.values()]
    result = []
    for goal_id, robot, target, release, native_request in planned:
        dispatches = by_goal[goal_id] if goal_id is not None else []
        attempt = next((r for r in dispatches if r["kind"] == "exp02_fixed_goal_attempt"), {})
        token = native_request["token"] if native_request else attempt.get("token")
        records = by_owner[robot, token]
        request = native_request or next(
            (r for r in records if r["kind"] == "rl_actual_nav2_goal_request"), {})
        requested_target = request.get("merge_map_target")
        uuid = request.get("request_uuid")
        owned = by_uuid[robot, uuid]
        response = next((r for r in records if r["kind"] == "rl_actual_nav2_goal_response"), {})
        acceptance = response.get("sim") if response.get("accepted") else None
        hq_terminal = None
        if exploration:
            hq_terminal = next((r for r in records if r["kind"] == "goal_terminal"
                                and r.get("uuid") == uuid), None)
            if acceptance is None:
                acceptance = next((r["sim"] for r in records if r["kind"] == "goal_accepted"
                                   and r.get("uuid") == uuid), None)
        accepted_stamps = [seconds(s.get("accepted_sim_ns")) for s in owned
                           if s.get("accepted_sim_ns")]
        if accepted_stamps and request.get("sim") is not None:
            measured = min(accepted_stamps)
            if measured >= request["sim"] - 0.25:
                acceptance = measured
        terms = [(r["sim"], STATUS[r["raw_status"]], "action_result")
                 for r in records if r["kind"] == "rl_actual_nav2_goal_result"
                 and STATUS.get(r["raw_status"]) in TERMINAL]
        terms.extend((r["sim"], STATUS[r["status"]], "runtime_status")
                     for r in runtime if r["kind"] == "action_status" and r["robot"] == robot
                     and r["goal"] == uuid and STATUS.get(r["status"]) in TERMINAL)
        terms.extend((r["g"], STATUS[r["status"]], "observer_status_receipt")
                     for r in owned if STATUS.get(r.get("status")) in TERMINAL)
        if not terms and hq_terminal and hq_terminal["status"] in TERMINAL:
            terms.append((hq_terminal["sim"], hq_terminal["status"], "original_hq_goal_terminal"))
        term = min(terms, default=(None, None, None))
        denial = next((r for r in records if r["kind"] == "a0_safety_ack"
                       and r["not_dispatched"]), {})
        if not started:
            state = "start_failure"
        elif term[0] is not None:
            state = term[1] if start <= term[0] <= end else "terminal_outside_window"
        elif response.get("accepted") is False:
            state = "action_rejected"
        elif denial:
            state = "safety_not_dispatched"
        elif attempt.get("allocator_rejection"):
            state = "allocator_rejected"
        elif acceptance is not None:
            state = "accepted_terminal_missing"
        elif request:
            state = "requested_acceptance_unverified"
        elif attempt:
            state = "attempt_not_dispatched"
        else:
            state = "not_attempted"
        reasons = [dict(source=g["kind"], detail=g)
                   for g in guards.get((robot, uuid), ())]
        reasons.extend(dict(source=r["kind"], detail=r.get("reason", r.get("status")))
                       for r in records if r["kind"] in {"timeout_cancel_dispatched", "goal_terminal"})
        reasons.extend(dict(source="run_stop_cancel_all", detail=dict(g=r["sim"], return_code=r["return_code"]))
                       for r in runtime if uuid and r["kind"] == "cancel_all" and r["robot"] == robot
                       and uuid in r.get("goal_ids", ()))
        if attempt.get("allocator_rejection"):
            reasons.append(dict(source="allocator", detail=attempt["allocator_rejection"]))
        if denial:
            reasons.append(dict(source="a0_safety_ack", detail=denial.get("safety_ack")))
        deferrals = [dict(g=r["sim"], planned_g=r["planned_g"], reason=r["reason"])
                     for r in dispatches if r["kind"] == "exp02_fixed_goal_deferred"]
        if deferrals:
            reasons.append(dict(source="fixed_goal_deferred", detail=deferrals[-1]["reason"]))
        feedback = sorted((r for r in owned if r.get("feedback")), key=lambda r: r["g"])
        result.append(dict(goal_id=goal_id, robot=robot, target=target, release_g=release,
                           attempt_g=attempt.get("sim"), request_g=request.get("sim"),
                           uuid=uuid, token=token, accepted_g=acceptance, outcome=state,
                           observed_terminal=term[1], terminal_g=term[0], terminal_source=term[2],
                           terminal_evidence_sources=sorted({t[2] for t in terms}),
                           terminal_evidence_disagreement=len({t[1] for t in terms}) > 1,
                           reason_evidence=reasons,
                           deferrals=deferrals,
                           valid_feedback_history=[
                               [r["g"], r["distance_remaining"], r["number_of_recoveries"]]
                               for r in feedback if r["distance_remaining"] is not None],
                           actual_goal_frame=request.get("actual_goal_frame"),
                           actual_goal_position=request.get("actual_goal_position"),
                           requested_merge_map_target=requested_target))
        if exploration:
            result[-1]["original_hq_goal_terminal"] = (
                dict(status=hq_terminal["status"], g=hq_terminal["sim"]) if hq_terminal else None)
        else:
            result[-1]["requested_displacement_from_nominal_m"] = (
                math.dist(target, requested_target) if requested_target is not None else None)
            resolution = next((r for r in dispatches if r["kind"] == "exp02_region_endpoint_resolution"
                               and r["robot"] == robot
                               and (not attempt or r["decision_id"] == attempt["decision_id"])), None)
            if resolution:
                result[-1]["region_endpoint_resolution"] = dict(
                    reason=resolution["resolution"], selected_target=resolution["selected_target"],
                    reserved_target=resolution["actual_target"],
                    selection_displacement_m=resolution["selection_displacement_m"],
                    max_displacement_m=resolution["max_displacement_m"], g=resolution["sim"])
    return result


def exploration_evidence(runtime, goals, wait_samples, robots, start, end, hq_log_present):
    """Original goal events and allocation snapshots from the frozen exploration arm."""
    rows = sorted((r for r in runtime if isinstance(r.get("sim"), (int, float))
                   and start <= r["sim"] <= end), key=lambda r: r["sim"])
    terminals = [r for r in rows if r["kind"] == "goal_terminal" and r.get("uuid")]
    first_successes = {}
    for r in terminals:
        if r["status"] == "succeeded":
            first_successes.setdefault(r["robot"], dict(g=r["sim"], uuid=r["uuid"], token=r["token"]))
    requested = next((r for r in rows if r["kind"] == "shared_navigation_activation_requested"), {})
    activated = next((r for r in rows if r["kind"] == "shared_navigation_map_activated"), {})
    zero_candidate = defaultdict(list)
    idle_snapshot_count = Counter()
    for row in rows:
        if row["kind"] not in {"rl_real_inference", "traditional_real_decision"}:
            continue
        obs = row.get("observed_state_and_candidates", {})
        for robot, count in zip(obs.get("robots", ()), obs.get("valid_counts", ())):
            if robot["state"] != "idle":
                continue
            name = robot["id"]
            idle_snapshot_count[name] += 1
            if count == 0:
                zero_candidate[name].append(dict(g=row["sim"], decision_id=row["decision_id"]))
    by_robot = {}
    for robot in robots:
        own_goals = [g for g in goals if g["robot"] == robot]
        own_waits = [r for r in wait_samples if r["robot"] == robot]
        by_robot[robot] = dict(
            observed_request_count=len(own_goals),
            execution_outcome_counts=dict(Counter(g["outcome"] for g in own_goals)),
            hq_terminal_counts=dict(Counter(r["status"] for r in terminals if r["robot"] == robot)),
            first_hq_goal_success=first_successes.get(robot),
            wait_count=len(own_waits),
            wait_condition_counts=dict(Counter(r["condition"] for r in own_waits)),
            wait_zero_candidate_count=sum(r["valid_count"] == 0 for r in own_waits),
            idle_candidate_snapshot_count=idle_snapshot_count[robot],
            idle_zero_candidate_snapshots=zero_candidate[robot])
    known = {(g["robot"], g["uuid"]) for g in goals}
    return dict(schema="exp02-exploration-outcomes-v1", hq_log_present=hq_log_present,
                robots=by_robot,
                shared_navigation=dict(request_logged_g=requested.get("sim"),
                                       activation_epoch_g=seconds(activated.get(
                                           "activation_sim_ns", requested.get("activation_sim_ns"))),
                                       activated_logged_g=activated.get("sim"),
                                       first_successes_at_request=requested.get("first_successes"),
                                       robot_map_stamps_g=activated.get("robot_map_stamps")),
                unmatched_hq_terminals=[r for r in terminals if (r["robot"], r["uuid"]) not in known],
                scope="Recorded Nav2 requests, UUID-bearing HQ terminals, and actual snapshots. "
                      "Snapshot counts precede conditional joint masking. Zero-candidate WAITs "
                      "use the original conditional valid_count at application.")


def xy_in_common(robot, frame, points, map_tf):
    if frame in {"merge_map", "world"}:
        return np.asarray(points, dtype=float)
    if (robot, frame) in map_tf:
        xy, yaw = map_tf[robot, frame]
        return transform(points, xy, yaw)
    return None


def matches_requested_endpoint(goal, frame, endpoint, map_tf, tolerance):
    if goal["actual_goal_frame"] == frame and goal["actual_goal_position"] is not None:
        return math.dist(endpoint, goal["actual_goal_position"][:2]) <= tolerance
    requested = goal.get("requested_merge_map_target")
    if requested is None:
        return False
    common = xy_in_common(goal["robot"], frame, endpoint, map_tf)
    return common is not None and math.dist(common, requested) <= tolerance


def route_evidence(streams, runtime, goals, map_tf, start, end, max_age, endpoint_tolerance):
    by_uuid = {(g["robot"], g["uuid"]): g for g in goals if g["uuid"]}
    plans = defaultdict(list)
    counts = Counter()
    source_rows = [(r["robot"], r["plan_g"], r["frame"], r["points"],
                    r.get("associated_request_uuid"), "hq_plan")
                   for r in runtime if r["kind"] == "exp02_nav2_plan"]
    source_rows.extend((r["robot"], r["g"], r["frame_id"], r["points"], None, "observer_plan")
                       for r in streams["plan"])
    for robot, g, frame, points, uuid, source in source_rows:
        if not start <= g <= end or len(points) < 2:
            continue
        counts[source] += 1
        target = by_uuid.get((robot, uuid))
        if not target:
            candidates = [goal for goal in goals if goal["robot"] == robot and goal["uuid"]
                          and goal["accepted_g"] is not None and goal["accepted_g"] <= g
                          and (goal["terminal_g"] is None or g <= goal["terminal_g"])
                          and matches_requested_endpoint(goal, frame, points[-1], map_tf, endpoint_tolerance)]
            if len(candidates) != 1:
                counts["no_unambiguous_goal"] += 1
                continue
            target = candidates[0]
        if (target["accepted_g"] is None or g < target["accepted_g"] - 0.25
                or (target["terminal_g"] is not None and g > target["terminal_g"])):
            counts["outside_active_goal"] += 1
            continue
        xy = xy_in_common(robot, frame, points, map_tf)
        if xy is None:
            counts["no_world_transform"] += 1
            continue
        counts["associated_transformed"] += 1
        plans[robot].append((g, xy, target["uuid"]))
    for timeline in plans.values():
        timeline.sort(key=lambda p: p[0])

    overlap = {}
    for a, b in combinations(sorted(plans), 2):
        events = sorted([(g, a, p, uid) for g, p, uid in plans[a]]
                        + [(g, b, p, uid) for g, p, uid in plans[b]], key=lambda x: x[0])
        latest = {}
        intervals = []
        tested = 0
        covered = 0.0
        for i, (t, robot, points, uid) in enumerate(events):
            latest[robot] = (t, points, uid)
            if len(latest) != 2:
                continue
            t0, pa, id_a = latest[a]
            t1, pb, id_b = latest[b]
            ga, gb = by_uuid[a, id_a], by_uuid[b, id_b]
            stop = min(events[i + 1][0] if i + 1 < len(events) else end,
                       t0 + max_age, t1 + max_age,
                       ga["terminal_g"] or end, gb["terminal_g"] or end)
            if stop <= t:
                continue
            tested += 1
            covered += stop - t
            p = first_intersection(pa, pb)
            if p is not None:
                if intervals and intervals[-1]["end_g"] == t and intervals[-1]["uuids"] == [id_a, id_b]:
                    intervals[-1]["end_g"] = stop
                else:
                    intervals.append(dict(start_g=t, end_g=stop, uuids=[id_a, id_b],
                                          example_common_xy=p))
        overlap[f"{a}/{b}"] = dict(compared_intervals=tested, compared_sim_s=covered,
                                   intersecting_plan_intervals=intervals,
                                   physical_or_temporal_collision_conclusion=None)
    return dict(counts=dict(counts), spatial_intersections=overlap,
                local_plan_receipts=sum(start <= r["g"] <= end for r in streams["local_plan"]),
                limitation="Only contemporaneous, goal-associated global centerlines in the "
                           "configured common frame. Paths have no timed traversal commitments."), plans


def first_intersection(a, b):
    """First intersection of two observed 2D polylines, including shared edges."""
    u, v = np.diff(a, axis=0), np.diff(b, axis=0)
    delta = b[None, :-1, :] - a[:-1, None, :]
    cross = lambda x, y: x[..., 0] * y[..., 1] - x[..., 1] * y[..., 0]
    denom = cross(u[:, None, :], v[None, :, :])
    eps = 1e-9
    not_parallel = abs(denom) > eps
    ts = cross(delta, v[None, :, :]) / np.where(not_parallel, denom, 1)
    ws = cross(delta, u[:, None, :]) / np.where(not_parallel, denom, 1)
    hit = np.argwhere(not_parallel & (ts >= -eps) & (ts <= 1 + eps)
                      & (ws >= -eps) & (ws <= 1 + eps))
    if len(hit):
        i, j = hit[0]
        return (a[i] + ts[i, j] * u[i]).tolist()
    ab = np.isclose(cross(delta, u[:, None, :]), 0, atol=eps)
    for i, j in np.argwhere(~not_parallel & ab):
        lower = np.maximum(np.minimum(a[i], a[i+1]), np.minimum(b[j], b[j+1]))
        upper = np.minimum(np.maximum(a[i], a[i+1]), np.maximum(b[j], b[j+1]))
        if np.all(lower <= upper + eps):
            axis = int(np.argmax(abs(u[i])))
            if abs(u[i, axis]) > eps:
                return (a[i] + (lower[axis] - a[i, axis]) / u[i, axis] * u[i]).tolist()
            if np.linalg.norm(v[j]) <= eps or abs(cross(a[i] - b[j], v[j])) <= eps:
                return a[i].tolist()
    return None


def resource_evidence(resources, witness, models, shared, footprint_corners, max_gap):
    evidence = {}
    for resource in resources:
        x0, y0, x1, y1 = resource["bounds"]
        polygon = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        closed = np.vstack((polygon, polygon[0]))
        nominal = set()
        for route in witness:
            waypoints = np.asarray(route["static_waypoints"])
            inside = np.all((waypoints >= [x0, y0]) & (waypoints <= [x1, y1]), axis=1)
            if any(inside) or first_intersection(waypoints, closed) is not None:
                nominal.add(route["robot"])
        entries = {}
        for robot, rows in models.items():
            if rows:
                t = np.array(sorted(rows))
                p = poly_batch(np.array([rows[g] for g in t]), footprint_corners)
                entries[robot] = under_threshold(t, signed_clearance(p, polygon), 0.0, max_gap)
        overlap = {}
        for pair, rows in shared.items():
            if rows:
                t = np.array(sorted(rows))
                a, b = np.array([rows[g] for g in t]).transpose(1, 0, 2)
                gap = np.maximum(signed_clearance(poly_batch(a, footprint_corners), polygon),
                                 signed_clearance(poly_batch(b, footprint_corners), polygon))
                overlap["/".join(pair)] = under_threshold(t, gap, 0.0, max_gap)
        evidence[resource["id"]] = dict(bounds=resource["bounds"],
                                        base_in_region=entries,
                                        nominal_participants=sorted(nominal),
                                        observed_occupants=sorted(r for r, e in entries.items()
                                                                  if e["intervals_g"] or e["isolated_samples_g"]),
                                        simultaneous_base_in_region=overlap)
    return evidence


def guard_evidence(runtime, start, end):
    inside = [r for r in runtime if isinstance(r.get("sim"), (float, int))
              and start <= r["sim"] <= end]
    waits = [dict(robot=r["robot"], g=r["sim"], condition=r.get("condition"),
                  valid_count=r.get("valid_count")) for r in inside if r["kind"] == "wait"]
    denied = [r for r in inside if r["kind"] == "active_route_guard_candidate"
              and r["admitted"] is False]
    deferrals = [r for r in inside if r["kind"] == "exp02_fixed_goal_deferred"]
    # Current runtime exposes instant decisions plus per-goal stalls. It lacks
    # a continuous measured waiting dependency graph and repeated cycle trace.
    return dict(decision_wait_samples=waits, fixed_goal_deferrals=deferrals,
                active_route_candidate_denials=denied,
                active_route_guard_threshold_m=ROUTE_ADMISSION_M,
                resource_wait_duration_sim_s=None, deadlock_count=None, livelock_count=None,
                deadlock_evidence="Unassessed without persistent active-task wait-for edges "
                                  "forming a cycle and a preregistered no-progress interval.",
                livelock_evidence="Unassessed without repeated change/backtrack cycles and "
                                  "independent evidence of insufficient net task progress.",
                limitation="Scheduler wait and goal deferral are point observations. Goal "
                           "guard requests can establish per-goal stalls, not mutual blocking.")


def wait_trace_evidence(rows, goals, model, start, end, min_duration, max_motion, model_gap):
    """Only replay explicit bounded observations of a dependency on a current holder."""
    owned = {(g["robot"], g["uuid"]): g for g in goals if g["uuid"] and g["accepted_g"] is not None}
    edges_by_pair = defaultdict(list)
    for row in rows:
        if row["kind"] != "wait_edge":
            continue
        waiter, holder = row["waiter"], row["holder"]
        goal = owned.get((waiter, row["waiter_uuid"]))
        if waiter == holder or holder not in model or not goal or not row["evidence"] or not row["resource"]:
            continue
        lo = max(start, goal["accepted_g"], row["start_g"])
        hi = min(end, goal["terminal_g"] or end, row["end_g"])
        if lo < hi:
            edges_by_pair[waiter, holder].append(dict(row, start_g=lo, end_g=hi))
    cycle_intervals = []
    for size in range(2, len(model) + 1):
        for group in combinations(sorted(model), size):
            for rest in permutations(group[1:]):
                cycle = (group[0], *rest)
                series = [edges_by_pair.get((a, b), ()) for a, b in zip(cycle, (*rest, group[0]))]
                if not all(series):
                    continue
                boundaries = sorted({row[k] for seq in series for row in seq for k in ("start_g", "end_g")})
                spans = []
                for lo, hi in zip(boundaries, boundaries[1:]):
                    sources = [{(row["waiter_uuid"], row["resource"]) for row in seq
                                if row["start_g"] <= lo and row["end_g"] >= hi} for seq in series]
                    if all(len(s) == 1 for s in sources):
                        owners = tuple(next(iter(s)) for s in sources)
                        if spans and spans[-1][1] == lo and spans[-1][2] == owners:
                            spans[-1][1] = hi
                        else:
                            spans.append([lo, hi, owners])
                for lo, hi, owners in spans:
                    distances = {}
                    for robot in cycle:
                        t = np.array(sorted(g for g in model[robot] if lo <= g <= hi))
                        coverage = span(t, lo, hi, model_gap)
                        if len(t) < 2 or coverage["missing_intervals_g"]:
                            continue
                        xy = np.array([model[robot][g][:2] for g in t])
                        distances[robot] = float(np.linalg.norm(xy - xy[0], axis=1).max())
                    gate_available = (min_duration is not None and max_motion is not None
                                      and len(distances) == len(cycle))
                    cycle_intervals.append(dict(
                        cycle=cycle, owned_goal_and_resource=owners,
                        start_g=lo, end_g=hi, duration_sim_s=hi-lo,
                        max_observed_displacement_m=distances,
                        deadlock_gate_qualified=(hi-lo >= min_duration and max(distances.values()) <= max_motion)
                        if gate_available else None,
                        resolution_verified=None, right_censored_at_window_end=hi == end))
    observed_count = (sum(c["deadlock_gate_qualified"] is True for c in cycle_intervals)
                      if edges_by_pair else None)
    if cycle_intervals and all(c["deadlock_gate_qualified"] is None for c in cycle_intervals):
        observed_count = None
    return dict(edges=[r for seq in edges_by_pair.values() for r in seq],
                cycle_intervals=cycle_intervals, deadlock_count=observed_count,
                minimum_wait_cycle_duration_sim_s=min_duration,
                maximum_robot_displacement_m=max_motion,
                deadlock_evidence="Counts observed cycles only. Requires explicit holder evidence, "
                                  "overlapping live UUIDs, frozen duration and max-motion gates, "
                                  "and full model sampling within the maximum gap. "
                                  "No inferred edges from close approaches or path intersection.")


def s06_induced_wait_evidence(workorder, run, runtime, goals, model, shared, cmd_vel, corners, start, end):
    """Certify separately the wait dependencies registered for the S06 injection."""
    spec = workorder["s06_induced_wait"]
    profile = workorder["motion_holds"]
    hold_path = run / "motion-hold.jsonl"
    driver_path = run / "drive_diagnostics.csv"
    gate_rows = list(jsonl(hold_path))
    by_hold = defaultdict(list)
    for row in gate_rows:
        if row.get("hold_id") and row.get("sim_ns") is not None:
            by_hold[row["hold_id"]].append(dict(row, g=seconds(row["sim_ns"])))
    driver = defaultdict(dict)
    if driver_path.is_file():
        with driver_path.open(newline="") as stream:
            for row in csv.DictReader(stream):
                driver[row["robot"]][float(row["driver_sim"])] = row
    resources = {row["id"]: np.array(row["bounds"]) for row in workorder["resources"]}
    owns = {robot: area for area, robot in spec["owners"].items()}
    outcomes = {(g["robot"], g["goal_id"]): g for g in goals}
    acceptances = {(r["robot"], r["accepted_uuid"]): r for r in runtime
                   if r["kind"] == "rl_actual_nav2_goal_response" and r["accepted"]
                   and r["accepted_uuid"] == r["request_uuid"]}
    closure_kinds = {"exp02_motion_hold_released", "exp02_motion_hold_aborted"}
    planned_break = min(h["release_g"] for h in profile["holds"])
    closures = {}
    matched = {}
    for hold in profile["holds"]:
        goal = outcomes[hold["robot"], hold["goal_id"]]
        rows = [r for r in by_hold[hold["id"]] if r["robot"] == hold["robot"]
                and r["goal_id"] == hold["goal_id"] and r["resource"] == hold["resource"]
                and goal["uuid"] and r["uuid"] == goal["uuid"] and r["token"] == goal["token"]]
        matched[hold["id"]] = rows
        closures[hold["id"]] = next((r for r in rows if r["kind"] in closure_kinds), None)
    first_scheduled_holds = [h["id"] for h in profile["holds"] if h["release_g"] == planned_break]
    first_release = next((closures[h] for h in first_scheduled_holds if closures[h]
                          and closures[h]["kind"] == "exp02_motion_hold_released"), None)
    assess_end = min(end, first_release["g"] if first_release else planned_break)
    eps = 1e-8
    checks = {}
    edges = []
    for hold in profile["holds"]:
        hid, robot, area = hold["id"], hold["robot"], hold["resource"]
        holder = spec["owners"][area]
        goal = outcomes[robot, hold["goal_id"]]
        accepted = acceptances.get((robot, goal["uuid"]))
        rows, closed = matched[hid], closures[hid]
        opened = next((r for r in rows if r["kind"] == "exp02_motion_hold_started"), None)
        entry = dict(waiter=robot, holder=holder, resource=area, goal_id=hold["goal_id"],
                     uuid=goal["uuid"], nav_outcome=goal["outcome"],
                     declared_blocking_edge=hid in spec["blocking_hold_ids"],
                     response_accepted_g=accepted["sim"] if accepted else None,
                     hold_started_g=opened["g"] if opened else None,
                     hold_ended_g=closed["g"] if closed else None,
                     hold_end_kind=closed["kind"] if closed else None,
                     first_observed_body_exit_g=None, edge_verified=False, issues=[])
        checks[hid] = entry
        if corners is not None and closed and closed["kind"] == "exp02_motion_hold_released":
            t = np.array(sorted(g for g in model[robot] if closed["g"] < g <= end))
            if len(t):
                x0, y0, x1, y1 = resources[owns[robot]]
                own_box = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
                base = poly_batch(np.array([model[robot][g] for g in t]), corners)
                outside = signed_clearance(base, own_box) >= spec["occupancy_margin_m"]
                observed = t[:-1][outside[:-1] & outside[1:] & (np.diff(t) <= spec["pose_gap_sim_s"])]
                if len(observed):
                    entry["first_observed_body_exit_g"] = float(observed[0])
        target = goal.get("requested_merge_map_target")
        if not accepted or target is None:
            entry["issues"].append("no_original_accepted_request")
        elif not np.all((resources[area][:2] < target) & (target < resources[area][2:])):
            entry["issues"].append("actual_request_outside_registered_resource")
        if not opened or not closed:
            entry["issues"].append("no_bounded_uuid_hold")
        if corners is None:
            entry["issues"].append("missing_effective_body_footprint")
        if entry["issues"]:
            continue
        lo = max(start, opened["g"], accepted["sim"])
        hi = min(assess_end, closed["g"], goal["terminal_g"] or end)
        held = [r for r in rows if r["kind"] == "exp02_motion_command" and r["state"] == "holding"
                and lo <= r["g"] < hi]
        suppressed = [r for r in held if r["safety_permitted"] and any(abs(v) > eps for v in r["requested"])
                      and all(abs(v) <= eps for v in r["applied"])]
        entry["nonzero_inputs_suppressed"] = len(suppressed)
        if not suppressed or any(not r["safety_permitted"] or any(abs(v) > eps for v in r["applied"])
                                 for r in held):
            entry["issues"].append("no_consistent_positive_inhibit_witness")
            continue
        lo = max(lo, suppressed[0]["g"])
        drive = driver[robot]
        drive_t = sorted(g for g in drive if lo <= g < hi)

        def fresh_zero(g):
            row = drive[g]
            return (float(row["state_sync"]) == 1. and abs(float(row["target_x"])) <= eps
                    and abs(float(row["target_rot"])) <= eps
                    and -eps <= g - float(row["rx_sim"]) <= spec["driver_gap_sim_s"])

        first_zero = next((g for g in drive_t if fresh_zero(g)), None)
        if first_zero is None or first_zero - lo > spec["driver_gap_sim_s"]:
            entry["issues"].append("driver_zero_receipt_unverified")
            continue
        lo = first_zero
        drive_t = [g for g in drive_t if g >= lo]
        entry["driver_coverage"] = span(drive_t, lo, hi, spec["driver_gap_sim_s"])
        if (len({drive[g]["consumed_seq"] for g in drive_t}) < 2
                or entry["driver_coverage"]["missing_intervals_g"] or not all(map(fresh_zero, drive_t))):
            entry["issues"].append("driver_zero_not_continuously_witnessed")
        public = [r for r in cmd_vel if r["robot"] == robot and lo <= r["g"] < hi]
        entry["public_cmd_coverage"] = span([r["g"] for r in public], lo, hi, spec["driver_gap_sim_s"])
        if (entry["public_cmd_coverage"]["unique_sim_samples"] < 2
                or entry["public_cmd_coverage"]["missing_intervals_g"]
                or any(v is None or abs(v) > eps for row in public for v in (*row["linear"], *row["angular"]))):
            entry["issues"].append("public_zero_command_not_continuously_witnessed")

        pair = tuple(sorted((robot, holder)))
        simultaneous = shared.get(pair, {})
        times = np.array(sorted(g for g in simultaneous if lo <= g < hi))
        entry["occupancy_coverage"] = span(times, lo, hi, spec["pose_gap_sim_s"])
        if len(times) < 2 or entry["occupancy_coverage"]["missing_intervals_g"]:
            entry["issues"].append("simultaneous_footprint_coverage_incomplete")
            continue
        bodies = [poly_batch(p, corners)
                  for p in np.array([simultaneous[g] for g in times]).transpose(1, 0, 2)]
        margins = {}
        for name, body in zip(pair, bodies):
            bounds = resources[owns[name]]
            margins[name] = float(min((body - bounds[:2]).min(), (bounds[2:] - body).min()))
        entry["minimum_inside_region_margin_m"] = margins
        entry["minimum_pair_body_gap_m"] = float(min(signed_clearance(*bodies)))
        if min(margins.values()) < spec["occupancy_margin_m"]:
            entry["issues"].append("owned_region_footprint_not_contained")
        if entry["minimum_pair_body_gap_m"] < spec["min_body_gap_m"]:
            entry["issues"].append("body_gap_below_registered_minimum")
        if not entry["issues"]:
            entry["edge_verified"] = True
            if entry["declared_blocking_edge"]:
                edges.append(dict(kind="wait_edge", waiter=robot, holder=holder,
                                  resource=area, waiter_uuid=goal["uuid"], start_g=lo, end_g=hi,
                                  evidence=f"test-induced {hid}: original action acceptance, "
                                  "UUID-bound inhibitor, zero drive receipts and simultaneous footprints"))
    wait = wait_trace_evidence(edges, goals, model, start, end, spec["min_cycle_sim_s"],
                               spec["max_motion_m"], spec["pose_gap_sim_s"])
    cleanup_seen = any(r["kind"] == "exp02_motion_relay_end" for r in gate_rows)
    relay_faults = [r for r in gate_rows if r["kind"] == "exp02_motion_relay_fault"]
    expected = set(spec["blocking_hold_ids"])
    all_edges = bool(expected) and len(edges) == len(expected)
    instrumented_break = (
        first_release["g"] if first_release and any(c["deadlock_gate_qualified"] is True
        and c["end_g"] == first_release["g"] for c in wait["cycle_intervals"])
        and all(entry["hold_ended_g"] is not None and entry["hold_ended_g"] > first_release["g"]
                for hid, entry in checks.items() if hid not in first_scheduled_holds) else None)
    return dict(schema=spec["version"], arm=spec["arm"], control_scope=spec["control_scope"],
                registered_limits={key: spec[key] for key in (
                    "min_cycle_sim_s", "max_motion_m", "pose_gap_sim_s", "driver_gap_sim_s",
                    "occupancy_margin_m", "min_body_gap_m")},
                hold_stream_present=hold_path.is_file(), driver_stream_present=driver_path.is_file(),
                closed_relay_witness=cleanup_seen, relay_faults=relay_faults,
                all_declared_edges_verified=all_edges,
                all_injected_holds_verified=all(e["edge_verified"] for e in checks.values()),
                administrative_hold_break_g=instrumented_break, per_hold=checks,
                observed_test_induced_cycle_count=wait["deadlock_count"] if all_edges else None,
                intervals=wait["cycle_intervals"],
                edges=wait["edges"],
                scope="Registered test-injected resource dependencies with real held Nav2 UUIDs. "
                      "Separate from native C0 waits. An administrative hold lift and a measured "
                      "physical exit are different events.")


def calibration_evidence(path, sensor_rate):
    if not path:
        return dict(path=None, chassis_and_separation_validated=False)
    summary = read_json(path)
    cleanup = read_json(path.parent / "cleanup.json")
    contract = read_json(path.parent / "contract.json")
    criteria = summary.get("criteria", {})
    body_validate = (criteria.get("confirmed_chassis_detection") is True
                     and criteria.get("confirmed_separation") is True
                     and contract.get("bumper_hz") == sensor_rate
                     and sensor_rate is not None
                     and cleanup.get("group_absent") is True and cleanup.get("port_released") is True
                     and cleanup.get("timeout") is False)
    return dict(path=str(path), criteria=criteria, phases=summary.get("phases"),
                original_cleanup=cleanup, bumper_hz=contract.get("bumper_hz"),
                chassis_and_separation_validated=body_validate,
                wheel_only_miss_validated=criteria.get("wheel_only_witness") is True,
                scope="Gazebo wall and base controls. Does not validate robot-to-robot "
                      "sensitivity at every orientation, contact duration, or all-link coverage.")


def number(s):
    val = float(s)
    if not math.isfinite(val) or val <= 0:
        raise argparse.ArgumentTypeError("expected a positive finite number")
    return val


def load_case(run, args):
    batch = run.parent
    order = args.workorder or batch / "workorders" / f"{run.name}.json"
    observer = args.observer or batch / "observe" / f"{run.name}.jsonl"
    native = args.native or batch / "observe" / f"{run.name}.native.jsonl"
    wait_trace = args.wait_trace or batch / "observe" / f"{run.name}.wait.jsonl"
    proof_path = batch / "post-exit" / run.name / "proof.json"
    proof = read_json(proof_path)
    closure_states = {"QUALIFIED_WINDOW", "STOPPED_WITH_CLOSURE", "UNQUALIFIED_PRESERVED"}
    journal = [r for r in jsonl(batch / "execution.jsonl") if r.get("slot") == run.name]
    if journal and journal[-1]["state"] not in closure_states:
        raise ValueError(f"{run.name}: wait for the runner to finish and record original closure")
    workorder = read_json(order)
    if not workorder:
        raise ValueError(f"{order}: no frozen workorder; supply --workorder")
    start, end = (workorder["window_g"] if "window_g" in workorder
                  else (workorder["start_g"], workorder["end_g"]))
    if end <= start:
        raise ValueError(f"{order}: evaluation window must have positive duration")
    runtime_paths = [run / "controller/allocation-events.jsonl", run / "events.jsonl"]
    runtime = [r for source in runtime_paths for r in jsonl(source)]
    result = read_json(run / "result.json")
    started = (result.get("smoke_started") is True and result.get("autonomy_start_sim") is not None
               or any(r["kind"] == "fixed_autonomy_epoch" and r.get("actual_autonomy_sim_ns")
                      for r in runtime))
    s06 = "s06_induced_wait" in workorder
    step = workorder.get("contact_clock_step_ns")
    streams, clock, unaligned, finished = timed_observer(
        observer, args.clock_max_age, include_cmd_vel=s06, contact_clock_step_ns=step)
    robots = ("tb1", "tb2", "tb3")
    map_tf = {}
    for row in streams["tf_static"]:
        for tf in row["transforms"]:
            if tf["frame_id"] == "merge_map" and tf["child_frame_id"] == "map":
                map_tf[row["robot"], "map"] = (tf["translation"][:2], angle(tf["rotation"]))
    sdf = run / "effective_contact_robot.sdf"
    corners, sensors = footprint(sdf) if sdf.is_file() else (None, {})
    contacts_rate = sensors.get("base_collision")
    calibration = calibration_evidence(args.calibration, contacts_rate)
    model, shared = model_samples(streams["model_states"], start, end, robots)
    pairs, motion, curves = geometry(model, shared, corners, start, end, args.model_gap, args.footprint_risk)
    contact_end = workorder.get("contact_end_g", end)
    contact = contact_summary(streams["contacts"], start, contact_end, robots, contacts_rate,
                              args.contact_gap, args.contact_merge_gap,
                              calibration["chassis_and_separation_validated"])
    if step is not None:
        bracketed = [r for r in streams["contacts"] if r.get("clock_bracketed") and start <= r["g"] <= contact_end]
        contact.update(clock_step_ns=step, clock_bracketed_samples=len(bracketed),
                       clock_bracketed_sequences={r: [x["seq"] for x in bracketed if x["robot"] == r]
                                                  for r in robots})
    native_contact = native_contact_summary(native, start, contact_end, robots, calibration,
                                            args.native_merge_gap, args.native_gap)
    guards = defaultdict(list)
    guard_paths = [run / "controller/nav-progress-guard.json", run / "controller/nav2-goal-guard.json"]
    for row in read_json(guard_paths[0]).get("events", ()):
        if row["kind"] == "stall_cancel_requested" and start <= seconds(row["source_odom_ns"]) <= end:
            guards[row["robot"], row["uuid"]].append(row)
    for row in read_json(guard_paths[1]).get("cancellation_requests", ()):
        if start <= row["sim"] <= end:
            guards[row["robot"], row["uuid"]].append(dict(row, kind="goal_occupied_cancel_required"))
    goals = task_outcomes(workorder, runtime, streams, guards, start, end, started)
    routes, plans = route_evidence(streams, runtime, goals, map_tf, start, end,
                                   args.plan_max_age, args.plan_endpoint_tolerance)
    wait = guard_evidence(runtime, start, end)
    if wait_trace.is_file():
        wait_settings = workorder.get("wait_evaluation", {})
        wait.update(wait_trace_evidence(jsonl(wait_trace), goals, model, start, end,
                                       wait_settings.get("min_cycle_sim_s"),
                                       wait_settings.get("max_motion_m"), args.model_gap))
    resources = (resource_evidence(workorder.get("resources", ()),
                                   workorder.get("geometry_witness", ()),
                                   model, shared, corners, args.model_gap)
                 if corners is not None else {})
    post_exit_qualified = (proof.get("original_run_stop_network_qualification") is True
                           and bool(proof.get("engineering_checks"))
                           and all(v is True for v in proof["engineering_checks"].values()))
    full_model = bool(pairs) and all(p["model_coverage"]["unique_sim_samples"] >= 2
                                     and not p["model_coverage"]["missing_intervals_g"] for p in pairs.values())
    outcomes = Counter(g["outcome"] for g in goals)
    status = ("start_failure" if not started
              else "all_fixed_goals_succeeded" if goals and outcomes["succeeded"] == len(goals)
              and workorder.get("mode", "fixed") == "fixed"
              else "started_with_unmet_fixed_goals" if workorder.get("mode", "fixed") == "fixed"
              else "started_exploration")
    qualification = dict(autonomy_started=started, original_post_exit_qualified=post_exit_qualified,
                         full_window_clock=bool(clock and min(clock) <= start and max(clock) >= end),
                         observer_closed=bool(finished and not finished.get("error")),
                         paired_model_coverage=full_model,
                         monitored_contact_coverage=contact["qualified_negative_for_monitored_stream"],
                         all_link_contact_coverage=False)
    qualification["eligible_for_monitored_stream_comparison"] = all(
        value for key, value in qualification.items() if key != "all_link_contact_coverage")
    qualification["native_contact_coverage"] = native_contact["whole_stream_window_coverage"]
    qualification["eligible_for_native_stream_comparison"] = (
        started and post_exit_qualified and full_model and qualification["full_window_clock"]
        and native_contact["eligible_for_native_stream_comparison"])
    qualified = qualification["eligible_for_monitored_stream_comparison"]
    summary = dict(schema="exp02-analysis-v1", case_id=run.name, scenario_id=workorder["scenario_id"],
                   evidence_class="qualified_monitored_stream" if qualified else "provisional",
                   qualification=qualification, calibration=calibration,
                   runner_closure=journal[-1] if journal else None,
                   files={str(p): p.is_file() for p in (order, observer, native, wait_trace, proof_path, sdf,
                          run / "result.json", run / "trajectories.csv", *runtime_paths, *guard_paths)},
                   window_g=[start, end], contact_window_g=[start, contact_end], status=status, run_result={k: result.get(k) for k in (
                       "autonomy_start_sim", "sim_elapsed", "error", "preflight", "gazebo_started",
                       "smoke_started", "observed_stop", "end_reason")},
                   map_coverage={"status": "not_evaluated",
                                 "reason": "Fixed navigation goals use action completion, not T95."}
                   if workorder.get("mode", "fixed") == "fixed" else {"status": "not_evaluated"},
                   body_footprint_corners_m=corners.tolist() if corners is not None else None,
                   contact=contact, native_contact=native_contact, robot_motion=motion, pair_proximity=pairs,
                   task_goals=goals, task_outcome_counts=dict(outcomes),
                   path_evidence=routes, resource_evidence=resources, waiting=wait,
                   static_workorder_claims=workorder.get("c0_feasibility"),
                   alignment=dict(clock_samples=len(clock), dropped_unaligned=unaligned,
                                  observer_end_present=finished is not None,
                                  observer_error=finished.get("error") if finished else None,
                                  clock_basis="Source header sim stamps where present and plausible; "
                                  "headerless data use last received /clock in bounded wall age.",
                                  model_states_time_is_receipt_estimate=True,
                                  nominal_common_transforms={robot: {"xy": xy, "yaw_rad": yaw}
                                                             for (robot, _), (xy, yaw) in map_tf.items()},
                                  footprint_pose_limit="Planar base_collision projection using yaw. "
                                                       "Ignores wheel and lidar and 3D pitch/roll."),
                   analysis_parameters=dict(clock_max_age=args.clock_max_age, model_gap=args.model_gap,
                                            contact_gap=args.contact_gap, contact_merge_gap=args.contact_merge_gap,
                                            native_gap=args.native_gap, native_merge_gap=args.native_merge_gap,
                                            plan_max_age=args.plan_max_age, footprint_risk=args.footprint_risk,
                                            plan_endpoint_tolerance=args.plan_endpoint_tolerance))
    if workorder.get("mode") == "exploration":
        summary["exploration"] = exploration_evidence(runtime, goals, wait["decision_wait_samples"],
                                                      robots, start, end, runtime_paths[0].is_file())
    if s06:
        induced = s06_induced_wait_evidence(workorder, run, runtime, goals, model, shared,
                                            streams["cmd_vel"], corners, start, end)
        count = induced["observed_test_induced_cycle_count"]
        expected = count == (1 if induced["arm"] == "cycle" else 0)
        released = all(h["hold_end_kind"] == "exp02_motion_hold_released" for h in induced["per_hold"].values())
        induced["eligible_instrument_result"] = (
            started and post_exit_qualified and qualification["observer_closed"]
            and induced["closed_relay_witness"] and not induced["relay_faults"]
            and induced["all_injected_holds_verified"] and released and expected
            and (induced["arm"] != "cycle" or induced["administrative_hold_break_g"] is not None))
        summary["s06_induced_wait"] = induced
    return summary, model, curves, plans, workorder


def plotted_segments(axis, t, values, max_gap, **kwargs):
    for indexes in np.split(np.arange(len(t)), np.flatnonzero(np.diff(t) > max_gap) + 1):
        if not len(indexes):
            continue
        label = kwargs.pop("label", None)
        if values.ndim == 2:
            axis.plot(*values[indexes].T, label=label, **kwargs)
        else:
            axis.plot(t[indexes], values[indexes], label=label, **kwargs)


def make_figure(path, summary, model, curves, plans, workorder, world):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig = plt.figure(figsize=(12.0, 9.0), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=[1, 1.25])
    xy_ax = fig.add_subplot(grid[:, 0])
    center_ax = fig.add_subplot(grid[0, 1])
    base_ax = fig.add_subplot(grid[1, 1], sharex=center_ax)
    task_ax = fig.add_subplot(grid[2, 1], sharex=center_ax)
    colors = {"tb1": "#07689f", "tb2": "#ba5624", "tb3": "#39794b"}
    start, end = summary["window_g"]
    gap = summary["analysis_parameters"]["model_gap"]
    if world.is_file():
        from scenarios import read_collision_boxes
        for x0, y0, x1, y1 in read_collision_boxes(world):
            xy_ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, color="#343a44", alpha=.30))
    for resource in workorder.get("resources", ()):
        x0, y0, x1, y1 = resource["bounds"]
        xy_ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, color="#a6aab1", alpha=0.2))
        xy_ax.annotate(resource["id"], (x0, y1), va="bottom", fontsize=8)
    for robot, rows in model.items():
        if rows:
            t = np.array(sorted(rows))
            xy = np.array([rows[g][:2] for g in t])
            plotted_segments(xy_ax, t, xy, gap, color=colors[robot], linewidth=2, label=robot)
            xy_ax.scatter(*xy[0], s=24, color=colors[robot])
            xy_ax.scatter(*xy[-1], s=40, marker="s", color=colors[robot])
        if plans.get(robot):
            _, points, _ = plans[robot][0]
            xy_ax.plot(*points.T, color=colors[robot], linestyle="--", alpha=.5, linewidth=1)
    adjusted = False
    for g in summary["task_goals"]:
        if g["target"] is not None:
            xy_ax.scatter(*g["target"], marker="x", s=46, color=colors[g["robot"]])
        if (g.get("requested_displacement_from_nominal_m") or 0) > 1e-6:
            xy_ax.scatter(*g["requested_merge_map_target"], marker="D", s=46,
                          facecolors="none", edgecolors=colors[g["robot"]])
            adjusted = True
    xy_ax.set(aspect="equal", xlabel="World x (m)", ylabel="World y (m)",
              title="Measured tracks, first matched plans (dashed)\n"
                    + ("Nominal goals (×) and shifted requests (◇)" if adjusted else "and workorder goals (×)"))
    if any(model.values()):
        xy_ax.legend(loc="best", frameon=False)
    for pair, (t, center, clear) in curves.items():
        plotted_segments(center_ax, t, center, gap, linewidth=1.25, label=pair)
        if clear is not None:
            plotted_segments(base_ax, t, clear, gap, linewidth=1.25, label=pair)
    center_ax.axhline(CENTER_ALERT_M, color="#6c7785", linestyle=":", label="0.30 m center alert")
    center_ax.set(ylabel="Center distance (m)", title="Same-sample pair distances")
    if curves:
        center_ax.legend(ncol=2, fontsize=8, frameon=False)
    else:
        center_ax.text(.5, .5, "No aligned pairs in window", transform=center_ax.transAxes, ha="center")
    base_ax.axhline(0, color="#6c7785", linestyle=":")
    if summary["analysis_parameters"]["footprint_risk"] is not None:
        base_ax.axhline(summary["analysis_parameters"]["footprint_risk"],
                        color="#6c7785", linestyle="--", alpha=.6)
    base_ax.set(ylabel="Signed base gap (m)", title="Oriented chassis geometry and contact reports")
    for source, color, line in (("contact", "#a22833", "-"), ("native_contact", "#613f9c", "--")):
        for evt in summary[source]["model_events"]:
            if evt["kind"] in {"robot_robot", "robot_environment"}:
                for ax in (base_ax, task_ax):
                    ax.axvline(evt["first_g"], color=color, linestyle=line, alpha=.55, linewidth=1.25)
    for i, goal in enumerate(summary["task_goals"]):
        c = colors[goal["robot"]]
        if goal["release_g"] is not None:
            task_ax.scatter(goal["release_g"], i, color=c, marker="|")
        if goal["accepted_g"] is not None:
            until = goal["terminal_g"] if goal["terminal_g"] is not None else end
            task_ax.plot([goal["accepted_g"], until], [i, i], color=c, linewidth=2)
        t = next((goal[key] for key in ("terminal_g", "request_g", "attempt_g", "release_g")
                  if goal[key] is not None), None)
        if t is not None and start <= t <= end:
            task_ax.scatter(t, i, marker="o" if goal["outcome"] == "succeeded" else "x", color=c)
    task_ax.set(yticks=list(range(len(summary["task_goals"]))),
                yticklabels=[f'{g["robot"]} {g["goal_id"] or ""} · {g["outcome"].replace("_", " ")}'
                             for g in summary["task_goals"]],
                xlim=(start, end), xlabel="Gazebo simulation clock G (s)",
                title="Goal releases, accepted spans and observed outcomes")
    task_ax.tick_params(axis="y", labelsize=7)
    for ax in (center_ax, base_ax, task_ax):
        ax.grid(alpha=.22)
    counts = summary["contact"]["model_event_counts"]
    fig.suptitle(f'{summary["case_id"]} / {summary["scenario_id"]} · {summary["evidence_class"]}\n'
                 f'{summary["status"].replace("_", " ")} · '
                 f'{counts.get("robot_robot", 0)} robot-pair contact episodes observed',
                 fontsize=13, weight="bold")
    fig.savefig(path, dpi=170)
    plt.close(fig)


def markdown(summary):
    count = summary["contact"]["model_event_counts"]
    native_count = summary["native_contact"]["observed_non_ground_episodes"]
    text = [
        f'# {summary["case_id"]} / {summary["scenario_id"]}',
        "",
        f'**{summary["status"]}** · {summary["evidence_class"]}',
        "",
        f'Gazebo evaluation window G {summary["window_g"][0]:g}–{summary["window_g"][1]:g} s.',
        "",
        f'Observed ROBOT–ROBOT episodes {count.get("robot_robot", 0)}. '
        f'Observed ROBOT–ENVIRONMENT episodes {count.get("robot_environment", 0)}. '
        f'{summary["contact"]["limitation"]}',
        "",
        f'Native non-ground episodes {native_count if native_count is not None else "unavailable"}. '
        f'{summary["native_contact"]["scope"]}',
        "",
        f'The descriptive base gap cutoff is {summary["analysis_parameters"]["footprint_risk"]:.2f} m. '
        f'The {ROUTE_ADMISSION_M:.2f} m route guard applies to candidate admission where enabled.',
        "",
        "| Robot | Displacement (m) | Measured trajectory length (m) |",
        "| --- | ---: | ---: |",
    ]
    fmt = lambda value: "unknown" if value is None else f"{value:.3f}"
    text.extend(f'| {robot} | {fmt(m.get("first_last_displacement_m"))} | '
                f'{fmt(m.get("measured_path_length_m"))} |'
                for robot, m in summary["robot_motion"].items())
    text.extend(["", "| Pair | Min center (m) | Min oriented base gap (m) | Below 0.30 m (s) | "
                 "Below base-gap threshold (s) |", "| --- | ---: | ---: | ---: | ---: |"])
    text.extend(f'| {pair} | {fmt(m.get("minimum_center_distance_m"))} | '
                f'{fmt(m.get("minimum_base_clearance_m"))} | '
                f'{fmt((m.get("center_alert") or {}).get("duration_sim_s"))} | '
                f'{fmt((m.get("base_proximity") or {}).get("duration_sim_s"))} |'
                for pair, m in summary["pair_proximity"].items())
    exploration = summary.get("exploration")
    if exploration:
        nav = exploration["shared_navigation"]
        text.extend(["", f'Shared navigation activation epoch G {fmt(nav["activation_epoch_g"])}. '
                     f'Activation observed at HQ G {fmt(nav["activated_logged_g"])}.',
                     "", "| Robot | Observed requests | HQ terminals | First HQ success G | WAITs | "
                     "Zero-candidate WAITs | Idle zero-candidate snapshots |",
                     "| --- | ---: | --- | ---: | ---: | ---: | ---: |"])
        for robot, row in exploration["robots"].items():
            first = row["first_hq_goal_success"] or {}
            terms = ", ".join(f"{k} {v}" for k, v in sorted(row["hq_terminal_counts"].items()))
            text.append(f'| {robot} | {row["observed_request_count"]} | {terms or "none recorded"} | '
                        f'{fmt(first.get("g"))} | {row["wait_count"]} | {row["wait_zero_candidate_count"]} | '
                        f'{len(row["idle_zero_candidate_snapshots"])} |')
    else:
        text.extend(["", "| Goal | Robot | Release G | Observed outcome | Terminal G |",
                     "| --- | --- | ---: | --- | ---: |"])
        text.extend(f'| {g["goal_id"] or "—"} | {g["robot"]} | {fmt(g["release_g"])} | '
                    f'{g["outcome"]} | {fmt(g["terminal_g"])} |'
                    for g in summary["task_goals"])
        region_goals = [g for g in summary["task_goals"] if g.get("region_endpoint_resolution")
                        or (g.get("requested_displacement_from_nominal_m") or 0) > 1e-6]
        if region_goals:
            text.extend(["", "| Goal | Nominal merge_map (m) | Requested merge_map (m) | "
                         "Request displacement (m) | Region resolution | Selected displacement (m) |",
                         "| --- | --- | --- | ---: | --- | ---: |"])
            for goal in region_goals:
                resolution = goal.get("region_endpoint_resolution", {})
                nominal = ", ".join(fmt(v) for v in goal["target"])
                requested = ", ".join(fmt(v) for v in goal["requested_merge_map_target"] or ())
                text.append(f'| {goal["goal_id"]} | {nominal} | {requested or "none recorded"} | '
                            f'{fmt(goal["requested_displacement_from_nominal_m"])} | '
                            f'{resolution.get("reason", "unknown")} | '
                            f'{fmt(resolution.get("selection_displacement_m"))} |')
    for resource, evidence in summary["resource_evidence"].items():
        planned = ", ".join(evidence["nominal_participants"]) or "none recorded"
        seen = ", ".join(evidence["observed_occupants"]) or "none observed"
        text.extend(["", f'**{resource}** · Nominal users {planned}. Observed base occupancy {seen}.'])
    stamps = summary["native_contact"].get("stamp_trace")
    if stamps:
        coverage = stamps["coverage"]
        if coverage is not None:
            text.extend(["", f'Native packet timestamp coverage used {coverage["unique_source_ticks"]} '
                         f'distinct ticks. Maximum window gap {coverage["max_window_gap_ns"] / 1e6:g} ms. '
                         f'Window duplicates {coverage["duplicate_source_packets"]}. '
                         f'Window regressions {coverage["adjacent_source_regressions"]}.'])
        else:
            text.extend(["", f'Native packet timestamp coverage is provisional ({stamps["error"]}).'])
    induced = summary.get("s06_induced_wait")
    if induced:
        count = induced["observed_test_induced_cycle_count"]
        text.extend(["", "## S06 test-induced waits", "",
                     f'Observed test-induced cycles {count if count is not None else "unknown"}. '
                     f'Instrumented hold break G {fmt(induced["administrative_hold_break_g"])}. '
                     f'{induced["scope"]}', "", induced["control_scope"],
                     "", "| Robot | Registered holder | Verified hold and occupancy | Hold end G | "
                     "First observed body exit G | Evidence issues |",
                     "| --- | --- | --- | ---: | ---: | --- |"])
        for hold in induced["per_hold"].values():
            issues = ", ".join(hold["issues"]) or "none"
            text.append(f'| {hold["waiter"]} | {hold["holder"]} | {hold["edge_verified"]} | '
                        f'{fmt(hold["hold_ended_g"])} | {fmt(hold["first_observed_body_exit_g"])} | {issues} |')
    text.extend(["", f'**Wait assessment** · {summary["waiting"]["deadlock_evidence"]} '
                 f'{summary["waiting"]["livelock_evidence"]}'])
    text.extend(["", "See [summary.json](summary.json) for sampling gaps, goal and guard evidence, "
                 "qualification, spatial overlap, and unknown labels.",
                 "", "![EXP-02 diagnostic figure](diagnostic.png)", ""])
    return "\n".join(text)


def make_batch_figure(path, cases):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, sharey=True, figsize=(13, max(3.0, 0.57 * len(cases) + 1.2)),
                             layout="constrained")
    points = (("minimum_center_distance_m", "Minimum center distance (m)", CENTER_ALERT_M),
              ("minimum_base_clearance_m", "Minimum signed base gap (m)", 0.0))
    y = np.arange(len(cases))
    for ax, (key, label, ref) in zip(axes, points):
        ax.axvline(ref, color="#6c7785", ls=":", lw=1)
        for row, i in zip(cases, y):
            if row[key] is not None:
                color = "#07689f" if row["evidence_class"] == "qualified_monitored_stream" else "#7e7f83"
                ax.scatter(row[key], i, color=color, zorder=3)
        ax.set_xlabel(label)
        ax.grid(axis="y", alpha=.25)
    successes = np.array([r["goal_outcomes"].get("succeeded", 0) for r in cases])
    misses = [sum(r["goal_outcomes"].values()) - hit for r, hit in zip(cases, successes)]
    axes[2].barh(y, successes, color="#39794b", label="Succeeded")
    axes[2].barh(y, misses, left=successes, color="#b16547", label="Other recorded outcome")
    axes[2].legend(loc="best", frameon=False, fontsize=8)
    axes[2].set_xlabel("Scheduled or recorded goals")
    axes[0].set(yticks=y, yticklabels=[f'{r["case_id"]} · {r["scenario_id"]}'
                                      + (" *" if r["evidence_class"] == "provisional" else "")
                                      for r in cases])
    axes[0].invert_yaxis()
    fig.suptitle("EXP-02 physical attempts · * provisional evidence")
    fig.savefig(path, dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description="Analyze actual EXP-02 ROS-direct records without launching simulation.",
        epilog="Per run: summary.json (auditable evidence), diagnostic.png, and report.md. "
        "Pass separate run directories to produce a batch comparison without mixing "
        "unqualified cases into success metrics. Unknown coverage or labels use null.")
    parser.add_argument("--run", type=Path, action="append", required=True, help="physical run directory")
    parser.add_argument("--output", type=Path, required=True, help="new directory for generated results")
    parser.add_argument("--workorder", type=Path, help="single-run override for workorders/<run>.json")
    parser.add_argument("--observer", type=Path, help="single-run override for observe/<run>.jsonl")
    parser.add_argument("--native", type=Path, help="single-run override for observe/<run>.native.jsonl. "
                        "v3 packet trace is read from the same path plus .stamps")
    parser.add_argument("--wait-trace", type=Path,
                        help="optional JSONL wait_edge rows with waiter, holder, waiter_uuid, resource, "
                             "start_g, end_g and evidence reference. Workorder wait_evaluation "
                             "sets min_cycle_sim_s and max_motion_m. No inferred edges.")
    parser.add_argument("--calibration", type=Path, help="actual calibrate.py summary.json")
    parser.add_argument("--model-gap", type=number, default=.30, help="max bridgeable model gap, sim s")
    parser.add_argument("--clock-max-age", type=number, default=.50,
                        help="max receipt age (wall s) and source/clock disagreement (sim s)")
    parser.add_argument("--contact-gap", type=number, default=.25,
                        help="provisional contact stream gap, sim s (10 Hz configured)")
    parser.add_argument("--contact-merge-gap", type=number, default=.15,
                        help="merge confirmed reports of the same collision-body pair within sim s")
    parser.add_argument("--native-gap", type=number, default=.010,
                        help="max accepted native physics witness gap, sim s")
    parser.add_argument("--native-merge-gap", type=number, default=.005,
                        help="episode merge gap for native physics collision-body pairs, sim s")
    parser.add_argument("--footprint-risk", type=number, default=.05,
                        help="descriptive base-to-base proximity cutoff (m), default one navigation cell")
    parser.add_argument("--plan-max-age", type=number, default=2.0,
                        help="max age of concurrently compared global plans, sim s")
    parser.add_argument("--plan-endpoint-tolerance", type=number, default=.50,
                        help="goal association tolerance (m) if no HQ association (Smac v4 default)")
    args = parser.parse_args()
    if len(args.run) > 1 and (args.workorder or args.observer or args.native or args.wait_trace):
        parser.error("input overrides require a single --run")
    if len({run.name for run in args.run}) != len(args.run):
        parser.error("--run basenames must be unique")
    args.output.mkdir(parents=True, exist_ok=False)
    batch = []
    for run in args.run:
        out = args.output / run.name if len(args.run) > 1 else args.output
        out.mkdir(exist_ok=True)
        summary, model, curves, plans, workorder = load_case(run, args)
        (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
        make_figure(out / "diagnostic.png", summary, model, curves, plans, workorder,
                    run / "effective_world.sdf")
        (out / "report.md").write_text(markdown(summary))
        batch.append(dict(case_id=run.name, scenario_id=summary["scenario_id"],
                          status=summary["status"], evidence_class=summary["evidence_class"],
                          qualification=summary["qualification"],
                          goal_outcomes=summary["task_outcome_counts"],
                          observed_contact_counts=summary["contact"]["model_event_counts"],
                          native_observed_contact_counts=summary["native_contact"]["model_event_counts"],
                          minimum_center_distance_m=min((m["minimum_center_distance_m"]
                              for m in summary["pair_proximity"].values()
                              if m.get("minimum_center_distance_m") is not None), default=None),
                          minimum_base_clearance_m=min((m["minimum_base_clearance_m"]
                              for m in summary["pair_proximity"].values()
                              if m.get("minimum_base_clearance_m") is not None), default=None)))
        print(json.dumps(batch[-1], allow_nan=False))
    if len(args.run) > 1:
        (args.output / "batch.json").write_text(json.dumps(batch, indent=2, allow_nan=False) + "\n")
        make_batch_figure(args.output / "comparison.png", batch)


if __name__ == "__main__":
    main()
