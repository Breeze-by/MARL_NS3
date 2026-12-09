#!/usr/bin/env python3
"""Summarize saved q418-style four-arm runs and render report figures offline."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import mean, stdev
import sys

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


ARMS = ("A0", "D0", "D500", "B")
CONTRASTS = ("B", "D500")
COLORS = dict(zip(ARMS, ("#4B5563", "#197A76", "#B86018", "#245C9A")))
SNAPSHOT_LABELS = {"complete": "批次已完成", "partial": "批次尚未完成"}
HIT = "CONFIRMED_REACHED"
MISS = "EXPLICITLY_UNREACHED_IN_OBSERVED_WINDOW"
FULL = {"QUALIFIED_REACHED_CONTINUE", "QUALIFIED_UNREACHED_CONTINUE"}
EXCLUDED = {"WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE",
            "TASK_INFORMATION_FRESHNESS_PROTECTION"}
DRIVER_CLASSIFICATION = {
    "FULL_WINDOW_REACHED": "QUALIFIED_REACHED_CONTINUE",
    "FULL_WINDOW_MISSED": "QUALIFIED_UNREACHED_CONTINUE",
    "TASK_EARLY_STOP": "TASK_INFORMATION_FRESHNESS_PROTECTION",
    "VALID_WINDOW_POSTSTOP_EXIT_FAILURE": "WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE",
    "ENGINEERING_OR_EVIDENCE_FAILURE": "ENGINEERING_OR_EVIDENCE_FAILURE",
    "PRE_AUTONOMY_INFRASTRUCTURE_FAULT": "PRE_AUTONOMY_INFRASTRUCTURE_FAULT",
}
PROOF_GATES = ("all_owners_writers_gone", "copy_complete", "disk_raw_retained",
               "original_safe_stop", "owned_requests_closed",
               "original_run_stop_network_qualification", "original_run_integrity")
GRID_STEP = 0.25  # Simulation seconds, shared across arms and maps.
EPS = 1e-8


def read_json(path):
    with path.open(encoding="utf-8") as stream:
        record = json.load(stream)
    if not isinstance(record, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return record


def optional_json(path, issues):
    try:
        return read_json(path)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as error:
        issues.append(f"{path.name}: {error}")
        return {}


def journal_events(path):
    last, started = {}, set()
    if path.is_file():
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    print(f"Warning: unreadable journal line in {path}", file=sys.stderr)
                    continue
                if event.get("dry_run"):
                    raise ValueError(f"{path}: dry-run events are not experimental evidence")
                last[event["slot"]] = event
                if event["state"] == "HOST_STARTED":
                    started.add(event["slot"])
    return last, started


def engineering_failure(classification):
    return bool(classification and (classification.startswith("ENGINEERING_")
                                    or classification == "PRE_AUTONOMY_INFRASTRUCTURE_FAULT"))


def arm_name(condition):
    return "D0" if condition == "A1" else condition


def coverage_samples(path, expected, budget):
    """Keep evaluator-valid observations, including its elapsed-zero baseline."""
    times, values = [], []
    previous = -math.inf
    with path.open(encoding="utf-8", newline="") as stream:
        rows = csv.DictReader(stream)
        if not {"elapsed_sim_s", "coverage", "map_quality_valid"} <= set(rows.fieldnames or ()):
            raise ValueError("missing required central-series columns")
        total = 0
        for row in rows:
            total += 1
            time = float(row["elapsed_sim_s"])
            value = float(row["coverage"])
            quality = row["map_quality_valid"].strip().lower()
            if (not 0 <= time <= budget + EPS or time < previous or not 0 <= value <= 1
                    or quality not in ("true", "false")):
                raise ValueError(f"invalid or unordered sample at CSV line {rows.line_num}")
            previous = time
            if quality == "true":
                times.append(min(time, budget))
                values.append(value)
    if expected and (expected.get("total"), expected.get("valid")) != (total, len(times)):
        raise ValueError("sample counts differ from row.json")
    return times, values


def wire_counts(cohort):
    if cohort is None:
        return None
    return dict(captured=cohort["denominator"],
                matched=cohort["status_counts"].get("DELIVERED_OBSERVED", 0),
                fraction=cohort.get("exact_success_rate"))


def transport_evidence(row, proof):
    latency_valid = row.get("source_to_hq_latency_measurement_status") == "OBSERVED_DELIVERED_MATCHES_ONLY"
    odom = (row.get("source_to_hq_latency_by_topic") or {}).get("/tb1/odom") if latency_valid else None
    hold = row.get("injected_hold_queue") or {}
    native = {key: row.get(key) for key in ("native_service_samples", "native_service_p95_sim_ms")}
    pacing = proof.get("pacing") or {}
    return dict(
        wire=wire_counts(row.get("wire_capture_to_destination_publish")),
        shared_navigation_wire=[
            dict(topic=flow["topic"], robot=flow["robot"], **wire_counts(flow["delivery"]))
            for flow in row.get("native_flow_summary") or []
            if flow["flow"] in {33, 34, 53, 54, 73, 74} and flow.get("delivery") is not None
        ],
        source_delivery_rate=row.get("source_delivery_rate"),
        source_to_hq_wall_ms=dict(n=row.get("source_to_hq_latency_samples"),
                                  mean=row.get("source_to_hq_mean_wall_ms"),
                                  p95=row.get("source_to_hq_p95_wall_ms")) if latency_valid else None,
        tb1_odom_source_to_hq_wall_ms={key: odom.get(key) for key in ("n", "p50", "p95")}
        if odom and odom.get("n") else None,
        injected_hold_wall_ms=dict(n=row.get("injected_hold_sample_n"),
                                   mean=row.get("injected_hold_mean_wall_ms"),
                                   p95=row.get("injected_hold_p95_wall_ms"),
                                   nominal=row.get("nominal_added_one_way_delay_wall_ms"))
        if hold.get("applicable") is True and hold.get("measurement_valid") is True else None,
        **native,
        physical_rtf=pacing.get("rtf"),
        pacing_lateness_p95_wall_ms=(pacing.get("lateness_wall_ms") or {}).get("p95"),
    )


def window_bounds(window):
    if window:
        return window.get("start"), window.get("end")
    return None, None


def read_run(slot, repo, budget, planned_start, event, host_started):
    slot_id = slot["id"]
    arm = arm_name(slot.get("experiment_condition") or slot["condition"])
    row_path = repo / slot["row_result_relative_repo"]
    proof_path = repo / slot.get("post_exit_proof_relative_repo", row_path.with_name("proof.json"))
    curve_path = repo / slot.get("coverage_series_relative_repo", row_path.parent / "T95/central_merged.csv")
    issues = []
    row = optional_json(row_path, issues)
    proof = optional_json(proof_path, issues)
    resolution = slot.get("resolution") or {}
    driver_state = event.get("state")
    resolved_state = resolution.get("state")
    q418_classification = row.get("batch_classification")
    if not q418_classification:
        result_path = repo / slot.get("classified_result_relative_repo", row_path.with_name("result.json"))
        q418_classification = optional_json(result_path, issues).get("batch_classification")
    q418_classification = q418_classification or resolution.get("q418_classification")
    classification = DRIVER_CLASSIFICATION.get(resolved_state or driver_state)
    if classification is None:
        if engineering_failure(driver_state) or (q418_classification is None and driver_state in FULL | EXCLUDED):
            classification = driver_state
        else:
            classification = q418_classification

    actual_window = (row.get("task_metric_actual_window") or row.get("autonomous_window")
                     or resolution.get("actual_window"))
    start, end = window_bounds(actual_window)
    reported_t95 = row.get("t95_sim_s", resolution.get("t95_sim_s"))
    report = dict(id=slot_id, logical_slot=slot.get("logical_slot", slot_id),
                  block=slot["block"], physics_seed=slot["physics_seed"],
                  state="pending", host_started=host_started or start is not None,
                  batch_classification=classification, driver_state=driver_state,
                  resolved_state=resolved_state, q418_classification=q418_classification,
                  engineering_error=resolution.get("analysis_error") or event.get("analysis_error")
                  or event.get("error") or row.get("original_run_error") or proof.get("original_run_error"),
                  full_qualified=False, full_engineering_qualified=row.get("full_engineering_qualified"),
                  task_window_measurement_qualified=row.get("task_window_measurement_qualified"),
                  actual_window=actual_window,
                  task_metric_status=row.get("task_metric_status", "UNKNOWN"),
                  task_metric_unknown_reason=row.get("task_metric_unknown_reason"),
                  outcome="unknown", reported_t95_sim_s=reported_t95, t95_sim_s=None,
                  restricted_time_sim_s=None, coverage_valid_samples=0,
                  coverage_span_sim_s=None, last_valid_coverage=None, transport=None, issues=issues)
    if engineering_failure(classification) or classification in EXCLUDED:
        report["state"] = "excluded"
        return report, None
    if resolved_state == "PENDING":
        return report, None
    if not classification and not issues:
        return report, None

    report["state"] = "incomplete_evidence"
    if not row or not proof:
        issues.extend(path.name + " unavailable" for path, record in
                      ((row_path, row), (proof_path, proof)) if not record)
        return report, None
    if (row.get("physical_slot") != slot_id or row.get("map") != slot["map"]
            or row.get("physics_seed") != slot["physics_seed"] or row.get("block") != slot["block"]
            or arm_name(row.get("experiment_condition") or row.get("condition")) != arm
            or (slot.get("case_relative_repo")
                and proof.get("case_relative_repo") != slot["case_relative_repo"])):
        issues.append("Row or proof identity differs from the plan slot")
        return report, None
    if (classification not in FULL or row.get("batch_classification") != classification
            or row.get("full_engineering_qualified") is not True
            or row.get("task_window_measurement_qualified") is not True
            or not all(proof.get(gate) is True for gate in PROOF_GATES)
            or start is None or end is None or end - start < budget - EPS
            or (planned_start is not None and abs(start - planned_start) > EPS)
            or window_bounds(proof.get("actual_window")) != (start, end)):
        issues.append("Full window and engineering qualification not corroborated by row and proof")
        return report, None
    report.update(state="full_qualified", full_qualified=True)
    if row.get("measurement_valid") is True:
        report["transport"] = transport_evidence(row, proof)

    status = report["task_metric_status"]
    if (status == HIT and classification == "QUALIFIED_REACHED_CONTINUE"
            and isinstance(reported_t95, (int, float)) and 0 <= reported_t95 <= budget + EPS):
        t95 = min(reported_t95, budget)
        report.update(outcome="reached", t95_sim_s=t95, restricted_time_sim_s=t95)
    elif (status == MISS and classification == "QUALIFIED_UNREACHED_CONTINUE"
          and "t95_sim_s" in row and reported_t95 is None):
        report.update(outcome="miss", restricted_time_sim_s=budget)
    elif status != "UNKNOWN":
        report["state"] = "incomplete_evidence"
        issues.append("Central T95 status, value and classification disagree")

    try:
        expected = (row.get("quality_counts") or {}).get("central_merged")
        times, values = coverage_samples(curve_path, expected, budget)
    except (OSError, ValueError, TypeError, AttributeError, csv.Error) as error:
        report["state"] = "incomplete_evidence"
        issues.append(f"Central coverage CSV unavailable or invalid: {error}")
        return report, None
    hit = next((time for time, value in zip(times, values) if value >= .95), None)
    if ((report["outcome"] == "reached" and (hit is None or abs(hit - report["t95_sim_s"]) > EPS))
            or (report["outcome"] == "miss" and (hit is not None or not times))):
        report.update(state="incomplete_evidence", outcome="unknown", t95_sim_s=None,
                      restricted_time_sim_s=None)
        issues.append("Central T95 outcome disagrees with saved quality-valid observations")
    if not times:
        return report, None
    report.update(coverage_valid_samples=len(times), coverage_span_sim_s=[times[0], times[-1]],
                  last_valid_coverage=values[-1])
    return report, (times, values)


def grid_values(curve, grid):
    times, values = curve
    index = np.searchsorted(times, grid + EPS, side="right") - 1
    inside = (index >= 0) & (grid <= times[-1] + EPS)
    return np.where(inside, np.asarray(values)[index], np.nan)


def stats(values):
    values = [value for value in values if value is not None]
    return dict(n=len(values), mean=mean(values) if values else None,
                sd=stdev(values) if len(values) > 1 else None)


def count_runs(runs):
    states = Counter(run["state"] for run in runs)
    outcomes = Counter(run["outcome"] for run in runs)
    return dict(planned=len(runs), terminal=states["full_qualified"] + states["excluded"],
                host_started=sum(run["host_started"] for run in runs),
                full_qualified=sum(run["full_qualified"] for run in runs),
                engineering_failure=sum(engineering_failure(run["batch_classification"]) for run in runs),
                task_early_stop=sum(run["batch_classification"] == "TASK_INFORMATION_FRESHNESS_PROTECTION"
                                    for run in runs),
                poststop_exit_failure=sum(run["batch_classification"] ==
                                          "WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE" for run in runs),
                excluded=states["excluded"], pending=states["pending"],
                incomplete_evidence=states["incomplete_evidence"],
                reached=outcomes["reached"], miss=outcomes["miss"], unknown=outcomes["unknown"],
                coverage_curves=sum(run["coverage_valid_samples"] > 0 for run in runs))


def arm_summary(runs):
    wires = [run["transport"]["wire"] for run in runs
             if run["transport"] and run["transport"]["wire"] is not None]
    captured = sum(wire["captured"] for wire in wires)
    matched = sum(wire["matched"] for wire in wires)
    return dict(counts=count_runs(runs), runs=runs,
                t95_reached_only=stats(run["t95_sim_s"] for run in runs),
                restricted_time=stats(run["restricted_time_sim_s"] for run in runs),
                wire_totals=dict(n_runs=len(wires), captured=captured, matched=matched,
                                 fraction=matched / captured if captured else None) if wires else None)


def contrast_summary(by_seed, arm):
    pairs = []
    for seed, runs in by_seed.items():
        reference, comparison = runs.get("D0"), runs.get(arm)
        if reference is None or comparison is None:
            continue
        pair = dict(physics_seed=seed, d0_id=reference["id"], comparison_id=comparison["id"],
                    d0_outcome=reference["outcome"], comparison_outcome=comparison["outcome"],
                    d0_t95_sim_s=reference["t95_sim_s"], comparison_t95_sim_s=comparison["t95_sim_s"],
                    d0_restricted_time_sim_s=reference["restricted_time_sim_s"],
                    comparison_restricted_time_sim_s=comparison["restricted_time_sim_s"])
        for metric in ("t95", "restricted_time"):
            d0 = pair[f"d0_{metric}_sim_s"]
            other = pair[f"comparison_{metric}_sim_s"]
            pair[f"{metric}_delta_sim_s"] = other - d0 if other is not None and d0 is not None else None
        pairs.append(pair)
    return dict(pairs=pairs, restricted_delta=stats(p["restricted_time_delta_sim_s"] for p in pairs),
                t95_delta_reached_pairs=stats(p["t95_delta_sim_s"] for p in pairs))


def save_figure(fig, path):
    fig.savefig(path, dpi=165, facecolor="white")
    plt.close(fig)


def plot_grid_steps(axis, grid, values, **style):
    for span in np.ma.clump_unmasked(np.ma.masked_invalid(values)):
        marker = "." if span.stop - span.start == 1 else None
        axis.step(grid[span], values[span], where="post", marker=marker, **style)


def coverage_figure(map_name, summary, grid, curves, path, writer):
    by_seed = sorted({run["physics_seed"] for arm in ARMS for run in summary["arms"][arm]["runs"]})
    colors = dict(zip(by_seed, plt.get_cmap("tab10").colors))
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True, sharey=True)
    fig.subplots_adjust(left=.09, bottom=.10, right=.97, top=.80, hspace=.30, wspace=.14)
    fig.suptitle(f"{map_name} · 中央融合图覆盖率", fontsize=17, weight="bold", y=.98)
    counts = summary["counts"]
    fig.text(.5, .92, f'{SNAPSHOT_LABELS[summary["status"]]} · 合格曲线 {counts["coverage_curves"]}/'
             f'{counts["planned"]} · 均值虚线处仅部分种子有观测',
             ha="center", color="#42536A")
    handles = [Line2D([], [], color=colors.get(seed, "#999999"), lw=1.4, label=str(seed))
               for seed in by_seed]
    handles.append(Line2D([], [], color="#172033", lw=2.6, label="各条件均值"))
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.5, .885),
               ncol=min(6, len(handles)), frameon=False, fontsize=9)
    for arm, axis in zip(ARMS, axes.flat):
        runs = summary["arms"][arm]["runs"]
        seed_grid = {}
        for run in runs:
            if run["id"] in curves:
                seed = run["physics_seed"]
                series = grid_values(curves[run["id"]], grid)
                seed_grid[seed] = series
                plot_grid_steps(axis, grid, 100 * series, color=colors.get(seed, "#999999"),
                                lw=1.15, alpha=.80)
        if seed_grid:
            stack = np.array(list(seed_grid.values()))
            support = np.isfinite(stack).sum(axis=0)
            average = np.divide(np.nansum(stack, axis=0), support,
                                out=np.full(len(grid), np.nan), where=support > 0)
            plot_grid_steps(axis, grid, 100 * average, color="#172033", lw=2.4, ls="--")
            plot_grid_steps(axis, grid, 100 * np.where(support == len(seed_grid), average, np.nan),
                            color="#172033", lw=2.4)
        else:
            support, average = np.zeros(len(grid), dtype=int), np.full(len(grid), np.nan)
            axis.text(.5, .45, "暂无合格的中央覆盖曲线", ha="center",
                      transform=axis.transAxes, color="#42536A")
        for i, time in enumerate(grid):
            writer.writerow((map_name, arm, time, "mean", "", int(support[i]),
                             average[i] if support[i] else ""))
            for seed, series in seed_grid.items():
                writer.writerow((map_name, arm, time, "seed", seed, int(np.isfinite(series[i])),
                                 series[i] if np.isfinite(series[i]) else ""))
        axis.set_title(f"{arm} · 合格曲线 {len(seed_grid)}/{len(runs)}", loc="left",
                       color=COLORS[arm], weight="bold")
        axis.set(xlim=(0, grid[-1]), ylim=(0, 103), yticks=(0, 25, 50, 75, 95))
        axis.axhline(95, color="#8A95A3", lw=.8, zorder=0)
        axis.grid(axis="y", alpha=.18)
    fig.supxlabel("自主探索用时（仿真秒）", y=.025)
    fig.supylabel("质量有效的中央覆盖率（%）", x=.02)
    save_figure(fig, path)


def paired_figure(map_name, summary, budget, path):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), layout="constrained")
    fig.suptitle(f'{map_name} · 中央 T95 与窗口限制用时的配对比较\n'
                 f'{SNAPSHOT_LABELS[summary["status"]]} · 仅纳入两轮均完整合格且结局已知的配对',
                 fontsize=15, weight="bold")
    for arm, axis in zip(CONTRASTS, axes):
        contrast = summary["contrasts"][f"{arm}-D0"]
        pairs = [pair for pair in contrast["pairs"] if pair["restricted_time_delta_sim_s"] is not None]
        for y, pair in enumerate(pairs):
            base = pair["d0_restricted_time_sim_s"]
            other = pair["comparison_restricted_time_sim_s"]
            axis.plot([base, other], [y - .10, y + .10], color="#ADB7C6", lw=1.1)
            for time, offset, condition, key in ((base, -.10, "D0", "d0_outcome"),
                                                   (other, .10, arm, "comparison_outcome")):
                axis.scatter(time, y + offset, color=COLORS[condition], s=34, zorder=3,
                             marker="o" if pair[key] == "reached" else "^")
        if not pairs:
            axis.text(.5, .5, "暂无完整合格且结局已知的配对", ha="center", transform=axis.transAxes,
                      color="#42536A")
        axis.set_title(f"{arm} − D0 · 纳入 {len(pairs)}/{len(contrast['pairs'])} 对")
        axis.set(xlim=(0, budget * 1.045), ylim=(max(len(pairs) - .5, .5), -.5),
                 yticks=range(len(pairs)), yticklabels=[str(p["physics_seed"]) for p in pairs],
                 xlabel="窗口限制用时（仿真秒）", ylabel="物理种子")
        axis.axvline(budget, color="#8A95A3", ls=":", lw=1)
        axis.grid(axis="x", alpha=.18)
        axis.legend(handles=[
            Line2D([], [], marker="o", ls="", color=COLORS["D0"], label="D0"),
            Line2D([], [], marker="o", ls="", color=COLORS[arm], label=arm),
            Line2D([], [], marker="^", ls="", color="#526276", label=f"未达标（按 {budget:g} 秒计）"),
        ], loc="upper center", bbox_to_anchor=(.5, -.18), ncol=3, frameon=False, fontsize=9)
    save_figure(fig, path)


def transport_figure(map_name, summary, path):
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 3.5), layout="constrained")
    fig.suptitle(f'{map_name} · 实测业务交付 · {SNAPSHOT_LABELS[summary["status"]]}',
                 fontsize=15, weight="bold")
    axes[0].set_xlabel("/tb1/odom 发布至中央收件的中位用时\n（匹配样本，真实毫秒）")
    axes[1].set_xlabel("TopicWire 捕获消息中匹配到目的端发布的比例（%）")
    for i, arm in enumerate(ARMS):
        evidence = [run["transport"] for run in summary["arms"][arm]["runs"] if run["transport"]]
        odom = [value["tb1_odom_source_to_hq_wall_ms"]["p50"] for value in evidence
                if value["tb1_odom_source_to_hq_wall_ms"] is not None]
        wire = [100 * value["wire"]["fraction"] for value in evidence
                if value["wire"] is not None and value["wire"]["fraction"] is not None]
        for axis, values in zip(axes, (odom, wire)):
            values = [value for value in values if value is not None]
            if values:
                axis.scatter(values, i + np.linspace(-.15, .15, len(values)) if len(values) > 1
                             else [i], color=COLORS[arm], s=24, alpha=.8)
            else:
                label = "同域 DDS" if arm == "A0" and axis is axes[1] else "缺测"
                axis.text(.05, i, label, transform=axis.get_yaxis_transform(), va="center",
                          color="#42536A")
    for axis in axes:
        axis.set(yticks=range(len(ARMS)), yticklabels=ARMS, ylim=(3.5, -.5))
        axis.grid(axis="x", alpha=.18)
    save_figure(fig, path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, default=Path(__file__).with_name("PLAN.json"))
    parser.add_argument("--output-directory", type=Path, required=True)
    parser.add_argument("--transport-plot", action="store_true")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    plan_path = args.plan
    plan = read_json(plan_path)
    effective_plan = plan_path.with_name("RESULTS_PLAN.json")
    if plan.get("named_retries") and plan_path.name == "PLAN.json" and effective_plan.is_file():
        plan_path = effective_plan
        plan = read_json(plan_path)
    budget = float(plan["budget"]["sim_budget"])
    if budget != 120:
        parser.error("This report uses a 120 simulation-second protocol")
    planned_start = plan["budget"].get("autonomy_start_G")
    journal, started = journal_events(args.plan.with_name("execution.jsonl"))
    maps, curves, roster, repeats = {}, {}, set(), set()
    predecessors = {}
    for slot in plan["slots"]:
        arm = arm_name(slot.get("experiment_condition") or slot["condition"])
        key = slot["map"], slot["physics_seed"], arm
        slot_id = slot["id"]
        if arm not in ARMS or key in repeats or slot_id in roster:
            parser.error(f"Unexpected arm or duplicate physical slot/map/seed/arm: {slot_id}")
        roster.add(slot_id)
        repeats.add(key)
        by_seed = maps.setdefault(slot["map"], {})
        runs = by_seed.setdefault(slot["physics_seed"], {})
        if runs and next(iter(runs.values()))["block"] != slot["block"]:
            parser.error(f"{slot_id}: same map and physics seed appear in different blocks")
        run, curve = read_run(slot, repo, budget, planned_start, journal.get(slot_id, {}), slot_id in started)
        runs[arm] = run
        if curve is not None:
            curves[slot_id] = curve
        if predecessor := slot.get("setup_predecessor"):
            prior = journal.get(predecessor, {})
            predecessors[predecessor] = dict(id=predecessor, successor_id=slot_id,
                                             physics_seed=slot["physics_seed"], arm=arm, map=slot["map"],
                                             host_started=predecessor in started,
                                             driver_state=prior.get("state"), error=prior.get("error"),
                                             t95_sim_s=None,
                                             amendment=slot.get("amendment_relative_repo"))
    if not roster:
        parser.error("The plan has no slots")

    batch_state = plan.get("batch_state")
    batch_closed = batch_state in (None, "COMPLETE")
    output = args.output_directory
    output.mkdir(parents=True, exist_ok=True)
    grid = np.arange(0, budget + GRID_STEP, GRID_STEP)
    font_path = "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"
    font_manager.fontManager.addfont(font_path)
    plt.rcParams.update({
        "font.family": font_manager.FontProperties(fname=font_path).get_name(),
        "axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False,
    })
    summary_maps, all_runs = {}, []
    with (output / "coverage-grid.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("map", "arm", "elapsed_sim_s", "series", "physics_seed", "n", "coverage_fraction"))
        for index, (map_name, by_seed) in enumerate(sorted(maps.items()), 1):
            by_seed = dict(sorted(by_seed.items()))
            runs = [run for group in by_seed.values() for run in group.values()]
            all_runs.extend(runs)
            counts = count_runs(runs)
            suffix = "" if len(maps) == 1 else f"-{index:02d}"
            figures = dict(coverage=f"coverage{suffix}.png", paired_t95=f"paired-t95{suffix}.png",
                           transport=f"transport{suffix}.png" if args.transport_plot else None)
            summary = dict(status="complete" if batch_closed and counts["terminal"] == counts["planned"]
                           else "partial",
                           counts=counts, figures=figures,
                           arms={arm: arm_summary([group[arm] for group in by_seed.values() if arm in group])
                                 for arm in ARMS},
                           contrasts={f"{arm}-D0": contrast_summary(by_seed, arm) for arm in CONTRASTS})
            summary_maps[map_name] = summary
            coverage_figure(map_name, summary, grid, curves, output / figures["coverage"], writer)
            paired_figure(map_name, summary, budget, output / figures["paired_t95"])
            if args.transport_plot:
                transport_figure(map_name, summary, output / figures["transport"])
    counts = count_runs(all_runs)
    status = "complete" if batch_closed and counts["terminal"] == counts["planned"] else "partial"
    summary_path = output / "multi-summary.json"
    summary_path.write_text(json.dumps(dict(
        schema="stage-v2-transport-multi-v1", plan=str(plan_path.resolve()), status=status,
        batch_state=batch_state,
        counts=counts, budget_sim_s=budget, coverage_grid_csv="coverage-grid.csv",
        method=dict(
            qualification="Both row qualification flags, full planned window and positive post-exit proof.",
            t95="Saved central metric. Only explicit misses with full qualification receive the cap.",
            coverage="Quality-valid central only. LOCF within first and last valid observations; "
                     "pointwise mean across supported seeds. CSV n reports pointwise support.",
            coverage_grid_step_sim_s=GRID_STEP,
            pairing="Same map and Gazebo physics seed. Each contrast requires both full known times.",
            sd="Sample SD. Null for fewer than two values.",
            transport="TopicWire denominator is capture, source receipt latency is matched wall time, "
                      "native service is simulated time, and hold excludes close drain.",
        ), maps=summary_maps, predecessor_attempts=list(predecessors.values()),
    ), ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{status}: {counts['terminal']}/{counts['planned']} terminal, "
          f"{counts['reached']} reached, {counts['miss']} full misses, {counts['unknown']} unknown")
    print(summary_path)


if __name__ == "__main__":
    main()
