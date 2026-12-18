"""Replay released A0/A2 receipts and compare against the EXP-07 freeze."""

import argparse
from functools import cache
from hashlib import sha256
import json
from pathlib import Path

from room_coordination import plain_selector, route_admission
from tools.exp03.rooms_compare import arm, coverage_metrics
from tools.exp05 import assignment, audit, maps_audit
from tools.exp05.maps_audit import read, save
from tools.exp06.audit import qualified_scene


FREEZE = Path("results/exploration-exp07/freeze.json")
PAIRS = {"e05maps": ("z0", "w0r", "p0"), "e06maps": ("o0", "x0", "r0", "h0r", "b0")}
REPRESENTATIVES = ("z0", "r2")


@cache
def bound_source(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def algorithms(ready):
    return {path: signature for path, signature in ready["exp02"]["source_bindings"].items()
            if path.startswith(("tools/", "net01/", "workspace/"))}


def check_installation(case, ready):
    # route_admission.attach only emits this marker for rl04_approach_v2.
    coord = ready["coordination_variant"]
    markers = {coord["coordination_marker"], coord["plain_marker"]}
    installed = {}
    with (case / "controller/allocation-events.jsonl").open() as stream:
        for line in stream:
            event = json.loads(line)
            if event["kind"] in markers:
                installed[event["kind"]] = event
                if installed.keys() == markers:
                    break
    route = installed["room_counterflow_applied"]
    selector = installed[coord["plain_marker"]]
    if not (route["revision"] == route_admission.REVISION == coord["coordination_revision"]
            and route["prefix_m"] == route_admission.PREFIX_M
            and route["separation_m"] == ready["actual_parameters"]["initial_route_pair_centreline_separation_m"]
            and selector["revision"] == coord["plain_revision"] and selector["pid"] == route["pid"]):
        raise ValueError(f"{case}: unexpected coordination or selector installation")
    if ready["exp05_maps"]["assignment_variant"] == "A0" and not (
            selector["reference_speed_m_s"] == plain_selector.REFERENCE_SPEED_M_S
            and selector["overlap_radius_m"] == plain_selector.OVERLAP_RADIUS_M
            and selector["allocation_period_sim_s"] == plain_selector.ALLOCATION_PERIOD_SIM_S):
        raise ValueError(f"{case}: unexpected A0 parameters")


def check_case(task, name):
    case = task / name
    ready = read(task / "ready" / f"{name}.json")
    order = read(Path(ready["exp02"]["workorder"]))
    scene = read(Path(ready["scene_relative_phase"]))
    post = task / "post-exit" / name
    cfg, net = ready["exp05_maps"], ready["network"]
    if not (read(post / "proof.json")["copy_complete"]
            and ready["case_relative_phase"] == str(case)
            and order["mode"] == "exploration" and order["physical_case_id"] == name
            and order["exp05_maps"] == cfg and cfg["assignment_variant"] == "A"+name[1]
            and order["window_g"] == [20, 140] and scene["maximum_decisions"] == 23
            and scene["maximum_autonomy_sim_s"] == 120 and net["direct_reference"]
            and net["ros_delay"]["condition"] == "A0"
            and ready["fixed_seeds"]["physics_seed"] == scene["physics_seed"]
            and ready["fixed_seeds"]["network_seed"] == net["native_rng_seed"]):
        raise ValueError(f"{case}: mismatched exploration order")
    if name[0] in "zwp":
        maps_audit.scene_inputs(scene, ready)
    else:
        qualified_scene(scene, ready)
    for path, signature in ready["exp02"]["source_bindings"].items():
        if bound_source(path) != signature:
            raise ValueError(f"{case}: sealed source changed: {path}")

    check_installation(case, ready)
    # analyze() invokes the original plain selector on A0 and select_joint on A2.
    # It checks the consumed READY, actual 701-vector, prefix masks and action UUIDs.
    replay = audit.analyze(case, maps=True)
    archive = read(task / "audit" / f"{name}.json")
    summary, _ = arm(case, task / f"analysis-{name}/summary.json", post / "T95/central_merged.csv")
    if not (summary["full_window"] and replay["totals"]["decisions"] == 23
            and all(archive[k] == v for k, v in replay.items())
            and all(archive[k] == summary[k] for k in ("coverage", "full_window", "contact", "minimum_base_clearance_m"))
            and archive["reference_cells"] == ready["reference"]["cells"]
            and archive["fixed_seeds"] == ready["fixed_seeds"]
            and archive["starts"] == ready["common_start_xy_yaw"]):
        raise ValueError(f"{case}: archived audit differs from replay")
    for key in ("central_merged", "local_union", "robot_received"):
        metrics, _ = coverage_metrics(post / f"T95/{key}.csv", True)
        if any(archive["views"][key][k] != v for k, v in metrics.items()):
            raise ValueError(f"{case}: {key} coverage changed")

    item = dict(id=name, session=replay["session"], order=ready["exp02"]["workorder"],
                ready=str(task / "ready" / f"{name}.json"), audit=str(task / "audit" / f"{name}.json"),
                source_snapshot=str(task / f"{name}-src"), decisions=replay["totals"]["decisions"],
                T95_s=summary["coverage"]["T95_s"], last=summary["coverage"]["coverage_last"],
                contact=summary["contact"])
    return ready, item


def shared_config(ready):
    net, coord = ready["network"], ready["coordination_variant"]
    keys = ("navigation_controller", "navigation_planner", "navigation_progress", "navigation_recovery",
            "navigation_peer_geometry", "navigation_shared_map", "navigation_seed_route")
    return dict(runtime_base=ready["runtime_base_source_commit"], hq=coord["hq_bootstrap"],
                localization=coord["localization_revision"], C0=coord["coordination_revision"],
                transport=net["ros_delay"], navigation={k: net[k]["revision"] for k in keys},
                window_g=[20, 140], F0="rl04_approach_v2", H11=False)


def build():
    maps, failures, sources = {}, [], {}
    shared = None
    for batch, starts in PAIRS.items():
        task = Path("local-runs") / batch
        for first in starts:
            key = first[0]
            a, baseline = check_case(task, first)
            b, candidate = check_case(task, key+"2")
            for k in ("map", "scene_sha256", "world_sha256", "common_start_xy_yaw", "fixed_seeds",
                      "reference", "actual_parameters"):
                if a[k] != b[k]:
                    raise ValueError(f"{key}: unpaired {k}")
            for ready in (a, b):
                if shared is None:
                    shared = shared_config(ready)
                if shared != shared_config(ready):
                    raise ValueError(f"{key}: changed common runtime")
                sources.update(algorithms(ready))
            maps[key] = dict(map=a["map"], scene=a["scene_relative_phase"], seeds=a["fixed_seeds"],
                             starts=a["common_start_xy_yaw"], cells=a["reference"]["cells"],
                             A0=baseline, A2=candidate)
            if first.endswith("r"):
                failed = first[:-1]
                result = task / failed / "result.json"
                status = read(result)
                events = [json.loads(line) for line in (task / "execution.jsonl").read_text().splitlines()]
                if status["preflight"] or status["smoke_started"] or not any(
                        e["slot"] == failed and e["state"] == "UNQUALIFIED_PRESERVED" for e in events):
                    raise ValueError(f"{failed}: incorrect startup failure classification")
                failures.append(dict(result=str(result), replacement=first))
    return dict(default_and_rollback="F0+A0+C0", candidate="F0+A2+C0", automatic_switch=False,
                common=shared, A0=dict(revision=plain_selector.REVISION,
                                      speed_m_s=plain_selector.REFERENCE_SPEED_M_S,
                                      overlap_m=plain_selector.OVERLAP_RADIUS_M,
                                      period_s=plain_selector.ALLOCATION_PERIOD_SIM_S),
                A2=dict(revision=b["coordination_variant"]["plain_revision"],
                        radius_m=assignment.select_joint.__kwdefaults__["radius"],
                        beta_per_m=assignment.select_joint.__kwdefaults__["beta"]),
                sources_sha256=sources, pairs=maps, startup_failures=failures)


def verify_reproduction(case, frozen):
    task, name = case.parent, case.name
    if name not in REPRESENTATIVES:
        raise SystemExit("Expected a z0 or r2 representative directory")
    with (task / "execution.jsonl").open() as stream:
        states = [e["state"] for e in map(json.loads, stream) if e["slot"] == name]
    if not states or states[-1] != "QUALIFIED_WINDOW":
        raise SystemExit(f"{case}: no qualified window; excluded from replay")
    proof = read(task / "post-exit" / name / "proof.json")
    if not (proof["all_owners_writers_gone"] and proof["copy_complete"]):
        raise SystemExit(f"{case}: no completed exit/copy proof; excluded from replay")
    new, result = check_case(task, name)
    original = frozen["pairs"][name[0]]["A"+name[1]]
    old = read(Path(original["ready"]))
    expected = {path: frozen["sources_sha256"][path] for path in algorithms(old)}
    if (algorithms(new) != expected or algorithms(old) != expected
            or shared_config(new) != frozen["common"] or old["network"]["session_id"] == result["session"]
            or any(new[k] != old[k] for k in ("scene_sha256", "world_sha256", "exp05_maps",
                                               "fixed_seeds", "common_start_xy_yaw", "reference", "actual_parameters"))
            or read(Path(result["order"])) != read(Path(original["order"]))):
        raise ValueError(f"{name}: reproduction input differs or session reused")
    print("reproduction", json.dumps(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--create", action="store_true", help="Create the freeze once. Cannot overwrite it.")
    mode.add_argument("--reproduction", type=Path, help="Verify one completed representative, e.g. local-runs/e07rep/r2.")
    args = parser.parse_args()
    if args.reproduction:
        verify_reproduction(args.reproduction, read(FREEZE))
    else:
        frozen = build()
        if args.create:
            save(FREEZE, frozen)
        elif read(FREEZE) != frozen:
            raise ValueError("EXP-07 freeze differs from the archived evidence")
        decisions = sum(m[a]["decisions"] for m in frozen["pairs"].values() for a in ("A0", "A2"))
        print(len(frozen["pairs"]), "pairs,", decisions, "decisions verified")
