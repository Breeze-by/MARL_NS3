#!/usr/bin/env python3
"""Compare the closed stage-v2 five-seed plain and fixed-PPO transport batches.

Use --archive-self-test with the same archived plan on both sides to exercise
the offline analysis. See --help for inputs and the summary.json contract.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import runpy
from types import SimpleNamespace


TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
ARCHIVE = TASK.with_name("stage-v2-transport-five")
ARMS = ("A0", "D0", "D500", "B")
POLICIES = ("simple", "ppo")
ROBOTS = ("tb1", "tb2", "tb3")
WINDOWS = ("full_window", "before_t95")
SAMPLE_INTERVAL = 0.10
# Archive intervals are nominally 0.10 s, with clock/callback jitter up to 0.14 s.
MAX_GAP = 0.15
EPS = 1e-8
ENGINEERING_CHECKS = (
    "identity_config_source", "clock", "pacing", "actual_attempt_timing",
    "adapter_process", "independent_wall_progress", "evidence_complete",
)
SUMMARY_SCHEMA = "stage-v2-transport-policy-comparison-v1"
FIGURES = dict(coverage="coverage.png", paired_t95="paired-t95.png",
               travel="robot-travel.png")
POLICY_COLORS = {"simple": "#16717A", "ppo": "#A74B29"}


def roster(plan, selector):
    if plan["batch_state"] != "COMPLETE":
        raise ValueError("Both RESULTS_PLAN files must have batch_state COMPLETE")
    slots = {}
    ids = set()
    blocks = {block["block"]: block for block in plan["seed_blocks"]}
    for slot in plan["slots"]:
        arm = slot["experiment_condition"]
        arm = "D0" if arm == "A1" else arm
        key = (slot["map"], slot["physics_seed"], slot["native_rng_seed"],
               slot["native_rng_run"], arm)
        block = blocks[slot["block"]]
        if (arm not in ARMS or key in slots or slot["id"] in ids
                or slot["selection_condition"] != selector
                or slot["resolution"]["state"] == "PENDING"
                or key[1:4] != (block["physics_seed"], block["network_seed"], block["native_rng_run"])
                or slot["scene_relative_repo"] != block["scene_relative_repo"]):
            raise ValueError(f"Unexpected or duplicate resolved slot: {slot['id']} ({key})")
        slots[key] = slot
        ids.add(slot["id"])
    groups = {}
    for (*seed, arm), slot in slots.items():
        groups.setdefault(tuple(seed), {})[arm] = slot["block"]
    if (len(groups) != 5 or len({key[0] for key in groups}) != 1
            or len({key[1] for key in groups}) != 5 or len({key[2] for key in groups}) != 5
            or any(set(arms) != set(ARMS) or len(set(arms.values())) != 1 for arms in groups.values())
            or len({arms["A0"] for arms in groups.values()}) != 5):
        raise ValueError("Expected exactly five distinct seed blocks on one map, each with all four arms")
    return slots


def load_trajectories(path):
    points = {robot: [] for robot in ROBOTS}
    errors = {}
    with path.open(encoding="utf-8", newline="") as stream:
        rows = csv.DictReader(stream)
        if not {"robot", "sim_s", "x", "y"} <= set(rows.fieldnames or ()):
            raise ValueError("missing robot/sim_s/x/y columns")
        for row in rows:
            robot = row["robot"]
            if robot not in points or robot in errors:
                continue
            try:
                point = tuple(float(row[field]) for field in ("sim_s", "x", "y"))
            except (TypeError, ValueError):
                errors[robot] = f"invalid true pose at CSV line {rows.line_num}"
                continue
            samples = points[robot]
            if not all(map(math.isfinite, point)) or (samples and point[0] <= samples[-1][0]):
                errors[robot] = f"non-finite pose or non-increasing sim_s at CSV line {rows.line_num}"
                continue
            samples.append(point)
    return points, errors


def robot_travel(points, start, end, issue=None):
    """Sum clipped segment lengths. A clipped linear segment has proportional length."""
    source_span = [points[0][0], points[-1][0]] if points else None
    target_span = [start, end] if start is not None and end is not None else None
    result = dict(distance_m=None, target_span_sim_s=target_span, source_span_sim_s=source_span,
                  sampled_span_sim_s=None, sampled_duration_sim_s=None, boundary_shortfall_sim_s=None,
                  max_sample_gap_sim_s=None, reason=issue)
    if issue or not points:
        result["reason"] = issue or "no true pose samples"
        return result
    lo, hi = max(start, points[0][0]), min(end, points[-1][0])
    if hi < lo or (hi == lo and start != end):
        result["reason"] = "no sampled span in target window"
        return result
    shortfall = [lo - start, end - hi]
    result.update(sampled_span_sim_s=[lo, hi], sampled_duration_sim_s=hi - lo,
                  boundary_shortfall_sim_s=shortfall)
    if max(shortfall) > SAMPLE_INTERVAL + EPS:
        result["reason"] = "window boundary shortfall exceeds one sampling interval"
        return result

    distances, gaps = [], []
    for (t0, x0, y0), (t1, x1, y1) in zip(points, points[1:]):
        overlap = min(t1, hi) - max(t0, lo)
        gap = t1 - t0
        if overlap > EPS:
            gaps.append(gap)
            distances.append(math.hypot(x1 - x0, y1 - y0) * overlap / gap)
        elif lo == hi and t0 < lo < t1:
            gaps.append(gap)
    result["max_sample_gap_sim_s"] = max(gaps, default=None)
    if gaps and max(gaps) > MAX_GAP + EPS:
        result["reason"] = "internal or boundary-bracketing true pose gap"
    else:
        result["distance_m"] = math.fsum(distances)
    return result


def travel_for_run(path, run):
    if not run["full_qualified"]:
        return {window: {robot: robot_travel([], None, None, "full autonomy window unqualified")
                         for robot in ROBOTS} for window in WINDOWS}
    start, end = (run["actual_window"][key] for key in ("start", "end"))
    try:
        points, errors = load_trajectories(path)
    except (OSError, ValueError, csv.Error) as error:
        points, errors = {}, dict.fromkeys(ROBOTS, str(error))
    t95 = run["t95_sim_s"]
    bounds = {"full_window": end, "before_t95": start + t95 if t95 is not None else None}
    return {
        window: {
            robot: robot_travel(points.get(robot, []), start, stop, errors.get(robot))
            if stop is not None else robot_travel([], None, None, "no observed central T95")
            for robot in ROBOTS
        } for window, stop in bounds.items()
    }


def travel_stats(values, prior):
    values = [value for value in values if value is not None]
    return dict(**prior.stats(values), min=min(values, default=None))


def run_travel_min(run, window):
    distances = [row["distance_m"] for row in run["travel"][window].values()]
    return min(distances) if all(value is not None for value in distances) else None


def policy_summary(runs, prior):
    return dict(
        counts=prior.count_runs(runs),
        t95_reached_only=prior.stats(run["t95_sim_s"] for run in runs),
        restricted_time=prior.stats(run["restricted_time_sim_s"] for run in runs),
        travel={
            window: dict(
                robots={robot: travel_stats((run["travel"][window][robot]["distance_m"]
                                            for run in runs), prior) for robot in ROBOTS},
                per_run_minimum=travel_stats((run_travel_min(run, window) for run in runs), prior),
            ) for window in WINDOWS
        },
    )


def paired_run(simple, ppo):
    pair = {key: simple[key] for key in ("arm", "map", "block", "physics_seed",
                                        "native_rng_seed", "native_rng_run")}
    for side, run in (("simple", simple), ("ppo", ppo)):
        pair[side] = {key: run[key] for key in ("id", "outcome", "t95_sim_s", "restricted_time_sim_s")}
    for metric in ("t95", "restricted_time"):
        key = f"{metric}_sim_s"
        left, right = simple[key], ppo[key]
        pair[f"{metric}_delta_sim_s"] = right - left if left is not None and right is not None else None
    return pair


def pair_stats(pairs, key, prior):
    vals = [pair[key] for pair in pairs if pair[key] is not None]
    return dict(**prior.stats(vals), ppo_slower=sum(x > EPS for x in vals),
                ppo_faster=sum(x < -EPS for x in vals), ties=sum(abs(x) <= EPS for x in vals))


def runtime_evidence(slot, arm, plan, prior):
    proof_path = REPO / slot["post_exit_proof_relative_repo"]
    witness_path = REPO / slot["runtime_witness_relative_repo"]
    issues = []
    proof = prior.optional_json(proof_path, issues)
    witness = prior.optional_json(witness_path, issues)
    geometry = witness.get("actual_geometry") or {}
    slam = witness.get("continuous_local_slam") or {}
    nav = witness.get("navigation_transport") or {}
    policy_events = witness.get("actual_policy_events")
    forwards = witness.get("actual_nn_forward_outputs")
    checks = proof.get("engineering_checks") or {}
    slots_n = len(plan["budget"]["decision_slots_G"])
    ppo = witness.get("frozen_ppo") or {}
    controller = proof.get("original_controller_exit") or {}
    owners = (proof.get("source_freshness_owned_roles") or {}).get("HQ")
    allocated_by = {
        (marker.get("kind"), marker.get("revision"), marker.get("pid"))
        for marker in witness.get("allocation_events", ())
    }
    is_ppo = slot["selection_condition"] == "ppo"
    if is_ppo:
        marker = ppo.get("application", {})
        allocated_by.add((marker.get("kind"), marker.get("revision"), marker.get("pid")))
    selector = plan["common_policy"]["selector"]
    selector_marker = "base26_frozen_ppo_applied" if is_ppo else "room_plain_selector_applied"
    owner = controller.get("pid")
    gates = dict(
        post_exit=all(proof.get(gate) is True for gate in prior.PROOF_GATES),
        proof_case=proof.get("case_relative_repo") == slot["case_relative_repo"]
        and proof.get("native_evidence_ram") == slot["native_evidence_ram"],
        engineering_checks=all(checks.get(key) is True for key in ENGINEERING_CHECKS),
        same_case_controller=controller.get("started") is True and owners == [owner]
        and controller.get("session_id") == slot["session_id"]
        and controller.get("case") == "/mnt/" + slot["case_relative_repo"]
        and (selector_marker, selector, owner) in allocated_by
        and ("room_counterflow_applied", "room-counterflow-v1", owner) in allocated_by,
        fixed_decision_schedule=proof.get("actual_attempt_count") == slots_n
        and policy_events == slots_n,
        live_geometry_and_seeds=geometry.get("actual_original_geometry") is True
        and geometry.get("scene") == "/mnt/" + slot["scene_relative_repo"]
        and (geometry.get("map"), geometry.get("physics_seed"),
             geometry.get("actual_native_seed"), geometry.get("actual_native_run"))
        == (slot["map"], slot["physics_seed"], slot["native_rng_seed"], slot["native_rng_run"])
        and set(geometry.get("spawn_command_xy_yaw", {})) == set(ROBOTS),
        live_slam=slam.get("applied_before_actions") is True
        and slam.get("case_directory") == "/mnt/" + slot["case_relative_repo"]
        and slam.get("revision") == plan["common_policy"]["slam"]
        and set(slam.get("actual_parameter_file_processes", {})) == set(ROBOTS),
        live_transport=witness.get("arm") == arm and nav.get("relay_trace_saved") is True
        and bool(nav.get("shared_map_application")) and bool(nav.get("active_route_application")),
        live_selector=(forwards == slots_n and witness.get("encoded_dimension") == 701
                       and ppo.get("checkpoint_sha256") == plan["fixed_selector_checkpoint"]
                       and ppo.get("actual_cpu_forward_calls") == slots_n
                       and ppo.get("optimizer_steps") == 0
                       and ppo.get("exact_original_conditional_masks") is True
                       and ppo.get("masked_argmax_matches") is True
                       and witness.get("matched_simple_case") == slot["plain_case"])
        if is_ppo else forwards == 0,
    )
    issues.extend(key for key, value in gates.items() if not value)
    return dict(valid=all(gates.values()), gates=gates, original_checks=checks,
                proof=str(proof_path), runtime_witness=str(witness_path), issues=issues,
                actual_policy_events=policy_events, actual_nn_forward_outputs=forwards,
                checkpoint_sha256=ppo.get("checkpoint_sha256"),
                controller_pid=owner, session_id=slot["session_id"],
                world_sha256=geometry.get("world_sha256"),
                spawn_command_xy_yaw=geometry.get("spawn_command_xy_yaw"))


def build_summary(paths, self_test, prior):
    plans = {policy: prior.read_json(path) for policy, path in paths.items()}
    simple_plan, ppo_plan = (plans[policy] for policy in POLICIES)
    expected_schemas = ("stage-v2-four-transport-five-v1",
                        "stage-v2-four-transport-five-v1" if self_test else "stage-v2-four-transport-ppo-v1")
    for (policy, plan), expected in zip(plans.items(), expected_schemas):
        if plan["schema"] != expected:
            raise ValueError(f"{policy}: expected {expected} RESULTS_PLAN")
        budget = plan["budget"]
        if (budget["sim_budget"], budget["autonomy_start_G"], budget["autonomy_end_G"]) != (120, 20, 140):
            raise ValueError(f"{policy}: expected the 120 s G20–G140 autonomy protocol")
    if (simple_plan["seed_blocks"] != ppo_plan["seed_blocks"]
            or simple_plan["budget"] != ppo_plan["budget"]
            or simple_plan["fixed_selector_checkpoint"] != ppo_plan["fixed_selector_checkpoint"]):
        raise ValueError("Preregistered seed/scene blocks, budget or checkpoint bindings differ")
    if not self_test and (REPO / ppo_plan["matched_simple_results"]).resolve() != paths["simple"]:
        raise ValueError("PPO RESULTS_PLAN does not bind the supplied simple RESULTS_PLAN")

    plain = roster(simple_plan, "plain")
    learned = roster(ppo_plan, "plain" if self_test else "ppo")
    if plain.keys() != learned.keys():
        raise ValueError("Selected map / physics seed / ns-3 seed and run / arm keys differ")
    case_paths = {policy: {(REPO / slot["case_relative_repo"]).resolve() for slot in slots.values()}
                  for policy, slots in zip(POLICIES, (plain, learned))}
    if any(len(cases) != 20 for cases in case_paths.values()) or (
            not self_test and case_paths["simple"] & case_paths["ppo"]):
        raise ValueError("Each real comparison entry must use its own physical case")

    journals = {policy: prior.journal_events(path.with_name("execution.jsonl"))
                for policy, path in paths.items()}
    arm_order = {arm: index for index, arm in enumerate(ARMS)}
    keys = sorted(plain, key=lambda key: (plain[key]["block"], arm_order[key[-1]]))
    runs, pairs, curves = [], [], {}
    for key in keys:
        map_name, _, native_seed, native_run, arm = key
        left, right = plain[key], learned[key]
        if any(left[field] != right[field] for field in
               ("block", "scene_relative_repo", "physical_path", "expected_ros_delay", "navigation_condition")):
            raise ValueError(f"Planned fixture, block or transport differs for {key}")
        matched = {}
        for policy, slot in zip(POLICIES, (left, right)):
            plan = plans[policy]
            journal, started = journals[policy]
            identity = slot["id"]
            run, curve = prior.read_run(slot, REPO, 120.0, 20.0,
                                        journal.get(identity, {}), identity in started)
            evidence = runtime_evidence(slot, arm, plan, prior)
            if run["full_qualified"] and (
                    not evidence["valid"] or prior.window_bounds(run["actual_window"]) != (20.0, 140.0)):
                run.update(state="incomplete_evidence", full_qualified=False, outcome="unknown",
                           t95_sim_s=None, restricted_time_sim_s=None, coverage_valid_samples=0,
                           coverage_span_sim_s=None, last_valid_coverage=None, transport=None)
                run["issues"].append("Live engineering qualification or exact autonomy window not corroborated")
                curve = None
            trajectory = REPO / slot["trajectory_relative_repo"]
            run.update(policy=policy, selector=plan["common_policy"]["selector"],
                       selection_condition=slot["selection_condition"], arm=arm, map=map_name,
                       native_rng_seed=native_seed, native_rng_run=native_run,
                       case_relative_repo=slot["case_relative_repo"], trajectory_csv=str(trajectory),
                       row_result=str(REPO / slot["row_result_relative_repo"]),
                       coverage_csv=str(REPO / slot["coverage_series_relative_repo"]), engineering=evidence)
            run["travel"] = travel_for_run(trajectory, run)
            run["travel_minimum_m"] = {window: run_travel_min(run, window) for window in WINDOWS}
            if curve is not None and run["full_qualified"]:
                curves[policy, identity] = curve
            matched[policy] = run
            runs.append(run)
        if all(run["engineering"]["valid"] for run in matched.values()):
            for field in ("world_sha256", "spawn_command_xy_yaw"):
                if matched["simple"]["engineering"][field] != matched["ppo"]["engineering"][field]:
                    raise ValueError(f"Live world or spawn mismatch for {key}")
        pairs.append(paired_run(matched["simple"], matched["ppo"]))

    summary = dict(
        schema=SUMMARY_SCHEMA, mode="archive_self_test" if self_test else "policy_comparison",
        plans={policy: str(path) for policy, path in paths.items()},
        map=keys[0][0], budget_sim_s=120.0, autonomy_span_sim_s=[20.0, 140.0],
        counts=dict(planned_comparison_entries=len(runs), physical_cases=20 if self_test else 40,
                    full_qualified=sum(run["full_qualified"] for run in runs),
                    planned_pairs=len(pairs)),
        method=dict(
            pairing="Exact map, Gazebo seed, ns-3 seed and RNG run, and arm with matching scene and transport.",
            t95="First observed central map with quality valid and coverage >= 95%. "
                "Only a qualified explicit full-window miss is assigned the budget, for restricted time.",
            delta="PPO minus simple. Actual T95 delta requires two hits.",
            coverage="Quality-valid observations carried forward within each curve's observed span. "
                     "Means use the available runs at each grid point.",
            coverage_grid_step_sim_s=prior.GRID_STEP,
            travel="Consecutive Gazebo model-state true x/y displacement sum. "
                   "Clip bracketed boundaries by linear interpolation. Never extrapolate. "
                   "A tolerated boundary shortfall is left unsummed.",
            boundary_tolerance_sim_s=SAMPLE_INTERVAL, max_trajectory_gap_sim_s=MAX_GAP,
            sd="Sample SD, null for n < 2. Null measurements are excluded from stats.",
        ),
        engineering={
            policy: dict(planned=20, live_witness_valid=sum(run["engineering"]["valid"]
                         for run in runs if run["policy"] == policy),
                         full_qualified=sum(run["full_qualified"] for run in runs if run["policy"] == policy))
            for policy in POLICIES
        },
        arms={}, runs=runs, pairs=pairs, figures=FIGURES, coverage_grid_csv="coverage-grid.csv",
    )
    for arm in ARMS:
        arm_pairs = [pair for pair in pairs if pair["arm"] == arm]
        entry = {policy: policy_summary([run for run in runs
                 if run["arm"] == arm and run["policy"] == policy], prior) for policy in POLICIES}
        entry["paired"] = dict(t95_delta=pair_stats(arm_pairs, "t95_delta_sim_s", prior),
                               restricted_delta=pair_stats(arm_pairs, "restricted_time_delta_sim_s", prior))
        summary["arms"][arm] = entry
    return summary, curves


def policy_labels(summary):
    if summary["mode"] == "archive_self_test":
        return {"simple": "归档简单规则", "ppo": "归档简单规则副本"}
    return {"simple": "简单规则", "ppo": "固定 PPO"}


def save_figures(output, summary, curves, prior, font_path):
    plt, np = prior.plt, prior.np
    prior.font_manager.fontManager.addfont(str(font_path))
    plt.rcParams.update({
        "font.family": prior.font_manager.FontProperties(fname=font_path).get_name(),
        "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False,
        "axes.labelcolor": "#24364B", "text.color": "#24364B",
    })
    labels = policy_labels(summary)
    test = "（归档自比较测试）" if summary["mode"] == "archive_self_test" else ""
    budget = summary["budget_sim_s"]
    grid = np.linspace(0, budget, round(budget / prior.GRID_STEP) + 1)
    runs_by_arm = {arm: [run for run in summary["runs"] if run["arm"] == arm] for arm in ARMS}

    fig, axes = plt.subplots(2, 2, figsize=(11, 7.3), sharex=True, sharey=True, constrained_layout=True)
    fig.suptitle(f"中央融合图覆盖率{test}", fontsize=17, weight="bold")
    with (output / summary["coverage_grid_csv"]).open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("arm", "policy", "elapsed_sim_s", "n", "mean_coverage_fraction"))
        for arm, axis in zip(ARMS, axes.flat):
            axis.set_title(arm, loc="left", weight="bold")
            axis.axhline(95, color="#657184", ls=":", lw=1)
            axis.set(xlim=(0, budget), ylim=(0, 102))
            axis.grid(alpha=.20)
            for policy in POLICIES:
                color = POLICY_COLORS[policy]
                observations = []
                style = "-" if policy == "simple" else "--"
                for run in runs_by_arm[arm]:
                    curve = curves.get((policy, run["id"])) if run["policy"] == policy else None
                    if curve is not None:
                        times, values = curve
                        axis.step(times, np.asarray(values) * 100, where="post", lw=.7, color=color, alpha=.20)
                        observations.append(prior.grid_values(curve, grid))
                raw = np.asarray(observations).reshape(-1, len(grid))
                n = np.isfinite(raw).sum(axis=0)
                mean = np.divide(np.nansum(raw, axis=0), n, out=np.full(grid.shape, np.nan), where=n > 0)
                writer.writerows((arm, policy, time, int(count), value if count else "")
                                 for time, count, value in zip(grid, n, mean))
                axis.step(grid, mean * 100, where="post", color=color, linestyle=style, lw=2.2,
                          label=f"{labels[policy]}（{len(observations)} 轮）")
            axis.legend(frameon=False, loc="lower right", fontsize=9)
    fig.supxlabel("自主开始后的仿真时间（秒）")
    fig.supylabel("中央质量有效覆盖率（%）")
    prior.save_figure(fig, output / FIGURES["coverage"])

    fig, axes = plt.subplots(2, 2, figsize=(11, 7.4), sharey=True, constrained_layout=True)
    fig.suptitle(f"同种子配对中央 T95{test}", fontsize=17, weight="bold")
    for arm, axis in zip(ARMS, axes.flat):
        axis.set_title(arm, loc="left", weight="bold")
        arm_pairs = [pair for pair in summary["pairs"] if pair["arm"] == arm]
        axis.axhline(budget, color="#657184", ls=":", lw=1)
        axis.set(ylim=(0, budget + 13), xlim=(-.5, 4.5))
        axis.set_xticks(range(len(arm_pairs)), [str(pair["block"]) for pair in arm_pairs])
        axis.grid(axis="y", alpha=.20)
        for x, pair in enumerate(arm_pairs):
            y = [pair[policy]["restricted_time_sim_s"] for policy in POLICIES]
            if all(value is not None for value in y):
                axis.plot([x - .13, x + .13], y, color="#8796A5", lw=1, zorder=2)
            for offset, policy, value in zip((-.13, .13), POLICIES, y):
                if value is not None:
                    marker = "v" if pair[policy]["outcome"] == "miss" else "o"
                    axis.scatter(x + offset, value, color=POLICY_COLORS[policy], marker=marker, s=42, zorder=3)
    handles = [prior.Line2D([], [], color=POLICY_COLORS[policy], marker="o", linestyle="none",
                            label=labels[policy]) for policy in POLICIES]
    handles.append(prior.Line2D([], [], color="#657184", marker="v", linestyle="none",
                                label="完整窗口未达，显示在预算线"))
    axes[0, 0].legend(handles=handles, frameon=False, loc="lower right", fontsize=9)
    fig.supxlabel("配对种子组")
    fig.supylabel("自主开始后的仿真用时（秒）")
    prior.save_figure(fig, output / FIGURES["paired_t95"])

    fig, axes = plt.subplots(4, 3, figsize=(12, 10), sharex=True, sharey=True, constrained_layout=True)
    fig.suptitle(f"完整自主窗口内的 Gazebo 真值行程{test}", fontsize=17, weight="bold")
    blocks = {block: i for i, block in enumerate(sorted({run["block"] for run in summary["runs"]}), 1)}
    furthest = max((sample["distance_m"] for run in summary["runs"]
                    for sample in run["travel"]["full_window"].values()
                    if sample["distance_m"] is not None), default=0)
    for row, arm in zip(axes, ARMS):
        for axis, robot in zip(row, ROBOTS):
            axis.set_title(f"{arm} · {robot}", loc="left", weight="bold")
            axis.grid(axis="y", alpha=.20)
            axis.set(xlim=(.5, 5.5))
            axis.set_xticks(list(blocks.values()), [str(block) for block in blocks])
            for run in runs_by_arm[arm]:
                value = run["travel"]["full_window"][robot]["distance_m"]
                policy = run["policy"]
                if value is not None:
                    offset, marker = (-.13, "o") if policy == "simple" else (.13, "s")
                    axis.scatter(blocks[run["block"]] + offset, value, color=POLICY_COLORS[policy],
                                 marker=marker, s=32)
    axes[0, 0].set_ylim(0, max(1, furthest * 1.12))
    axes[0, 0].legend(handles=[
        prior.Line2D([], [], color=POLICY_COLORS[policy], marker=marker, linestyle="none",
                     label=labels[policy]) for policy, marker in zip(POLICIES, ("o", "s"))
    ], frameon=False, loc="lower right", fontsize=9)
    fig.supxlabel("配对种子组")
    fig.supylabel("逐车累计二维行程（米）")
    prior.save_figure(fig, output / FIGURES["travel"])


def markdown_table(headers, rows):
    def line(values):
        return "| " + " | ".join(map(str, values)) + " |"

    return [line(headers), line(["---"] * len(headers)), *(line(row) for row in rows), ""]


def number(value):
    return "—" if value is None else f"{value:.2f}"


def series(stats, show_min=False):
    description = f"{number(stats['mean'])} ± {number(stats['sd'])}"
    if show_min:
        description += f"，最小 {number(stats['min'])}"
    return f"{description}（n={stats['n']}）"


def format_report(summary, output):
    labels = policy_labels(summary)
    counts = summary["counts"]
    title = "阶段导航底座 v2 · 选点策略四路配对比较"
    if summary["mode"] == "archive_self_test":
        title = "归档自比较测试 · 阶段导航底座 v2 四路比较"
    plan_links = " · ".join(f"[{labels[key]}结果计划]({os.path.relpath(path, output)})"
                            for key, path in summary["plans"].items())
    lines = [
        f"# {title}", "",
        f"{summary['map']} 的五组 Gazebo 与 ns-3 种子覆盖 A0、D0、D500、B。"
        f"共 {counts['planned_pairs']} 对，{counts['physical_cases']} 个物理工单，"
        f"两列共有 {counts['full_qualified']}/{counts['planned_comparison_entries']} 个合格完整窗口。", "",
        f"{plan_links} · [机器可读汇总](summary.json) · [覆盖曲线网格与样本数](coverage-grid.csv)", "",
        "## 工程资格", "",
        "每轮核对原始测量、停止和复制证明，以及同轮的真实地图与种子、SLAM、传输和选择器运行见证。"
        "配对另核对两侧真实世界和三车起点。逐轮验收项和证据路径见 JSON。", "",
        *markdown_table(("策略列", "运行见证通过", "工程合格完整窗口"), (
            (labels[policy], f"{data['live_witness_valid']}/{data['planned']}",
             f"{data['full_qualified']}/{data['planned']}")
            for policy, data in summary["engineering"].items()
        )),
        "## 中央覆盖率与 T95", "",
        "T95 取中央首个质量有效且覆盖至少 95% 的实测样本。完整窗口明确未达时，"
        "仅在 120 秒限制用时中计作 120 秒。均值后的 SD 为样本标准差。覆盖均值在逐轮首末有效样本之间用最近观测计算。", "",
    ]
    arm_rows, pair_rows, distance_rows = [], [], {window: [] for window in WINDOWS}
    for arm, entry in summary["arms"].items():
        for policy in POLICIES:
            values = entry[policy]
            n = values["counts"]
            arm_rows.append((arm, labels[policy], n["reached"], n["miss"], n["unknown"],
                             series(values["t95_reached_only"]), series(values["restricted_time"])))
            for window in WINDOWS:
                travel = values["travel"][window]
                distance_rows[window].append((arm, labels[policy],
                    *(series(travel["robots"][robot], show_min=True) for robot in ROBOTS),
                    series(travel["per_run_minimum"], show_min=True)))
        paired = entry["paired"]
        directions = paired["restricted_delta"]
        pair_rows.append((arm, series(paired["t95_delta"]), series(directions),
                          f"{directions['ppo_slower']} / {directions['ppo_faster']} / {directions['ties']}"))
    lines += markdown_table(("条件", "策略列", "达标", "完整未达", "未知",
                             "达标轮 T95（仿真秒）", "限制用时（仿真秒）"), arm_rows)
    lines += [
        f"![中央覆盖率]({FIGURES['coverage']})", "",
        f"![同种子配对 T95]({FIGURES['paired_t95']})", "",
        "### 配对差值", "",
        f"差值为{labels['ppo']}减{labels['simple']}。正值表示前者用时更长。实际 T95 差值要求双侧达标。", "",
        *markdown_table(("条件", "实际 T95 差（仿真秒）", "限制用时差（仿真秒）", "较慢 / 较快 / 持平"),
                        pair_rows),
        "## Gazebo 真值行程", "",
        "完整窗口以实际自主起止时刻 G20–G140 为目标，逐车累计连续真实位姿的二维位移。"
        "边界有两侧观测时线性裁切。边界仅差一拍（最多 0.10 仿真秒）时累计到实际样本，"
        "逐轮 JSON 保留计入跨度和缺口。超过 0.15 仿真秒的内部或裁切跨样本间隔使该车行程缺测。", "",
        "每轮三车均有有效行程才计算三车最小值。最小值可用于筛查投入不均，协作成效还需结合目标分派、区域覆盖和导航记录判断。", "",
        "### 完整窗口行程（米）", "",
        *markdown_table(("条件", "策略列", *ROBOTS, "每轮三车最短行程"), distance_rows["full_window"]),
        f"![逐轮逐车真值行程]({FIGURES['travel']})", "",
        "### 截至首次观测 T95 的行程（米）", "",
        "此表仅汇总有观测 T95 的轮次。不同轮的终点由各自首次达标时间决定。", "",
        *markdown_table(("条件", "策略列", *ROBOTS, "每轮三车最短行程"), distance_rows["before_t95"]),
        "## 逐轮结果", "",
    ]
    states = {"miss": "完整未达", "unknown": "未知"}
    lines += markdown_table(("条件", "种子组", "策略列", "工单", "中央 T95",
                             *[f"{robot} 行程（米）" for robot in ROBOTS], "三车最短（米）"), (
        (run["arm"], run["block"], labels[run["policy"]],
         f"[{run['id']}]({os.path.relpath(run['row_result'], output)})",
         number(run["t95_sim_s"]) if run["outcome"] == "reached" else states[run["outcome"]],
         *(number(run["travel"]["full_window"][robot]["distance_m"]) for robot in ROBOTS),
         number(run["travel_minimum_m"]["full_window"])) for run in summary["runs"]
    ))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "summary.json: arms[arm].simple and .ppo each contain counts, t95_reached_only, "
        "restricted_time and travel[window].robots[robot] / .per_run_minimum. "
        "arms[arm].paired contains aggregate t95_delta and restricted_delta. "
        "runs[] contains per-slot outcomes, evidence and travel[window][robot]. "
        "pairs[] contains per-seed PPO-minus-simple deltas. Windows: full_window, before_t95."
    ))
    parser.add_argument("--simple-plan", type=Path, default=ARCHIVE / "RESULTS_PLAN.json")
    parser.add_argument("--ppo-plan", type=Path, default=TASK / "RESULTS_PLAN.json")
    parser.add_argument("--output-directory", type=Path, required=True,
                        help="New output directory inside this task's local-runs directory")
    parser.add_argument("--archive-self-test", action="store_true",
                        help="Label the comparison as a test and require identical archive inputs")
    parser.add_argument("--font-path", type=Path,
                        default=Path("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"),
                        help="Matplotlib font file with Chinese glyphs")
    args = parser.parse_args()
    paths = {"simple": args.simple_plan.resolve(), "ppo": args.ppo_plan.resolve()}
    output = args.output_directory.resolve()
    if args.archive_self_test != (paths["simple"] == paths["ppo"]):
        parser.error("Identical inputs require --archive-self-test with the same --simple-plan and --ppo-plan")
    if TASK not in output.parents or output.exists():
        parser.error("Use a new output subdirectory under stage-v2-transport-ppo")
    if not args.font_path.is_file():
        parser.error(f"Chinese font file unavailable: {args.font_path}; use --font-path")
    os.environ.setdefault("MPLCONFIGDIR", str(TASK / ".matplotlib"))
    prior = SimpleNamespace(**runpy.run_path(str(ARCHIVE / "plot_multi.py")))
    try:
        summary, curves = build_summary(paths, args.archive_self_test, prior)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    output.mkdir(parents=True)
    save_figures(output, summary, curves, prior, args.font_path)
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    report = output / "README.md"
    report.write_text(format_report(summary, output), encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()
