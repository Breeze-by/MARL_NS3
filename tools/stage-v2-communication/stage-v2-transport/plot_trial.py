#!/usr/bin/env python3
"""Plot recorded four-arm smoke evidence from a q418-style plan, offline."""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use('Agg')
from matplotlib import font_manager
from matplotlib.lines import Line2D
import matplotlib.pyplot as plt

REPO = Path(__file__).resolve().parents[2]
ARMS = ('A0', 'D0', 'D500', 'B')
VIEWS = {
    'central_merged': ('中央融合图', '#1D557F', '-'),
    'local_union': ('本地图并集', '#199682', '--'),
    'robot_received': ('机器人端实收融合图', '#BD5D2A', ':'),
}
ROBOTS = dict(zip(('tb1', 'tb2', 'tb3'), ('#1D557F', '#BD5D2A', '#7049A1')))
NETWORK = {
    'source_delivery_rate': ('源发布到中央的交付率（%）', 100),
    'source_to_hq_p95_wall_ms': ('已匹配交付的 P95 延迟（真实毫秒）', 1),
}


def read_json(path):
    with path.open(encoding='utf-8') as stream:
        record = json.load(stream)
    if not isinstance(record, dict):
        raise ValueError('预期 JSON 对象')
    return record


def read_evidence(path, reader):
    """Keep an unavailable input local to its case and report its file name."""
    try:
        return reader(path), None
    except FileNotFoundError as error:
        return None, f'缺少 {Path(error.filename or path).name}'
    except (OSError, ValueError, KeyError, csv.Error, ET.ParseError) as error:
        return None, f'{path.name} 读取失败（{error}）'


def number(value):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def csv_rows(path, columns):
    with path.open(encoding='utf-8', newline='') as stream:
        rows = csv.DictReader(stream)
        if not set(columns).issubset(rows.fieldnames or ()):
            raise ValueError('缺少列 ' + ', '.join(columns))
        yield from rows


def coverage_series(path, expected):
    times, coverage = [], []
    total = malformed = 0
    for row in csv_rows(path, ('elapsed_sim_s', 'coverage', 'map_quality_valid')):
        total += 1
        time, value = number(row['elapsed_sim_s']), number(row['coverage'])
        quality = (row['map_quality_valid'] or '').strip().lower()
        if (time is None or time < 0 or (times and time < times[-1])
                or value is None or not 0 <= value <= 1 or quality not in ('true', 'false')):
            malformed += 1
            if times:
                times.append(times[-1])
                coverage.append(math.nan)
            continue
        times.append(time)
        coverage.append(value if quality == 'true' else math.nan)
    valid = [(t, v) for t, v in zip(times, coverage) if math.isfinite(v)]
    partial = bool(malformed or (expected is not None and (
        expected.get('total') != total or expected.get('valid') != len(valid))))
    return times, coverage, {
        'status': 'partial' if partial else 'available' if valid else 'no_quality_valid_samples',
        'total_samples': total, 'valid_samples': len(valid), 'malformed_rows': malformed,
        'last_valid': dict(elapsed_sim_s=valid[-1][0], coverage=valid[-1][1]) if valid else None,
    }


def trajectories(path, window):
    tracks = {robot: [] for robot in ROBOTS}
    malformed = 0
    for row in csv_rows(path, ('sim_s', 'robot', 'x', 'y')):
        time, x, y = (number(row[key]) for key in ('sim_s', 'x', 'y'))
        track = tracks.get(row['robot'])
        if track is None or None in (time, x, y) or (track and time < track[-1][0]):
            malformed += 1
            continue
        if window is None or window[0] <= time <= window[1]:
            track.append((time, x, y))
    return tracks, malformed


def world_overlay(path):
    # Reuse the evaluator's collision projection, including world/state poses.
    from multi_robot_exploration.rl_world import ProjectedWorld

    scene = read_json(path)
    world = ProjectedWorld(REPO / scene['world_relative_phase'], REPO / 'assets/gazebo_models', 'A',
                           reference_positions=[(r['x'], r['y']) for r in scene['robots']])
    return world.obstacles, world.bounds


def case_window(row):
    window = row.get('task_metric_actual_window') or row.get('autonomous_window') or {}
    start, end = (number(window.get(key)) for key in ('start', 'end'))
    return (start, end) if None not in (start, end) and start < end else None


def network_values(row):
    values = dict.fromkeys(NETWORK)
    if row.get('measurement_valid') is True and row.get('task_window_measurement_qualified') is True:
        rate = number(row.get('source_delivery_rate'))
        latency = number(row.get('source_to_hq_p95_wall_ms'))
        samples = number(row.get('source_to_hq_latency_samples'))
        if rate is not None and 0 <= rate <= 1:
            values['source_delivery_rate'] = rate
        if (latency is not None and latency >= 0 and samples and samples > 0
                and row.get('source_to_hq_latency_measurement_status') == 'OBSERVED_DELIVERED_MATCHES_ONLY'):
            values['source_to_hq_p95_wall_ms'] = latency
    return values


def outcome_label(report, budget):
    classification = report['batch_classification'] or ''
    status, t95, window = (report[key] for key in ('task_metric_status', 't95_sim_s', 'actual_window'))
    if classification.startswith('ENGINEERING_'):
        return '工程失败 · T95 未知'
    if status == 'CONFIRMED_REACHED' and t95 is not None:
        outcome = f'中央 T95 {t95:.2f} 秒'
    elif status == 'EXPLICITLY_UNREACHED_IN_OBSERVED_WINDOW':
        outcome = '观测窗口内未达 T95'
    else:
        outcome = 'T95 未知' if report['row_available'] else '缺少后处理结果 · T95 未知'
    if classification == 'WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE':
        return '停止后退出失败 · ' + outcome
    if classification == 'TASK_INFORMATION_FRESHNESS_PROTECTION':
        return '信息新鲜度保护停止 · ' + outcome
    if (report['driver_state'] or '').startswith('ENGINEERING_'):
        return '驱动验收阻断 · ' + outcome
    if window and budget is not None and window[1] - window[0] < budget - 1e-8:
        return f'窗口提前结束（{window[1] - window[0]:.2f} 秒）· ' + outcome
    return outcome


def read_case(slot, journal_state):
    post = REPO / slot['row_result_relative_repo']
    row, row_issue = read_evidence(post, read_json)
    row = row or {}
    classification = row.get('batch_classification')
    if not classification:
        result_path = REPO / (slot.get('classified_result_relative_repo') or post.with_name('result.json'))
        result, _ = read_evidence(result_path, read_json)
        classification = (result or {}).get('batch_classification')
        if not classification and (journal_state or '').startswith('ENGINEERING_'):
            classification = journal_state
    status = row.get('task_metric_status', 'UNKNOWN')
    if (classification or '').startswith('ENGINEERING_'):
        status = 'UNKNOWN'
    t95 = number(row.get('t95_sim_s')) if status == 'CONFIRMED_REACHED' else None
    window = case_window(row)
    report = dict(id=slot['id'], row_available=row_issue is None, batch_classification=classification,
                  driver_state=journal_state,
                  task_metric_status=status, t95_sim_s=t95, actual_window=window,
                  full_engineering_qualified=row.get('full_engineering_qualified'),
                  task_window_measurement_qualified=row.get('task_window_measurement_qualified'),
                  coverage={}, network=network_values(row), issues=[row_issue] if row_issue else [])

    central_path = REPO / (slot.get('coverage_series_relative_repo') or post.parent / 'T95/central_merged.csv')
    curves = {}
    for name in VIEWS:
        path = central_path if name == 'central_merged' else central_path.with_name(name + '.csv')
        expected = (row.get('quality_counts') or {}).get(name)
        series, issue = read_evidence(path, lambda source: coverage_series(source, expected))
        if issue:
            report['coverage'][name] = dict(status='unavailable', issue=issue)
        else:
            times, values, report['coverage'][name] = series
            curves[name] = times, values

    nav_path = REPO / (slot.get('navigation_transport_relative_repo') or post.with_name('navigation-transport.json'))
    nav, issue = read_evidence(nav_path, read_json)
    activations = (nav or {}).get('activated_shared_phase')
    activation_time = next((time for event in activations or []
                            if set(ROBOTS) <= set(event.get('robot_map_stamps') or {})
                            and (time := number(event.get('sim'))) is not None), None)
    report['navigation_transport'] = dict(
        status='unavailable' if activations is None else 'observed',
        shared_activation_sim_s=activation_time,
        shared_activation_elapsed_sim_s=(activation_time - window[0]
                                         if activation_time is not None and window
                                         and window[0] <= activation_time <= window[1] else None),
        active_route_snapshots=(nav or {}).get('active_route_snapshots'),
        issue=issue or (nav or {}).get('detail'))

    trajectory_path = REPO / (slot.get('trajectory_relative_repo') or row.get('trajectory_relative_repo')
                              or Path(slot['case_relative_repo']) / 'trajectories.csv')
    recorded, issue = read_evidence(trajectory_path, lambda source: trajectories(source, window))
    tracks, malformed = recorded if recorded is not None else ({}, 0)
    report['trajectories'] = dict(
        scope='observed_window' if window else 'all_recorded', malformed_rows=malformed, issue=issue,
        robots={robot: dict(samples=len(track), first_sim_s=track[0][0], last_sim_s=track[-1][0])
                if track else dict(samples=0, first_sim_s=None, last_sim_s=None)
                for robot, track in tracks.items()})
    return report, curves, tracks


def panels(title, labels):
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 8.2))
    fig.subplots_adjust(left=.10, right=.97, top=.83, bottom=.08, hspace=.49, wspace=.27)
    fig.suptitle(title, y=.98, size=17, weight='bold')
    fig.legend(handles=labels, loc='upper center', bbox_to_anchor=(.5, .94), ncol=len(labels),
               frameon=False)
    return fig, axes.flat


def note(axis, message, x=.02, y=.04):
    axis.text(x, y, message, transform=axis.transAxes, fontsize=9, va='bottom', color='#43546A',
              bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=2))


def plot_coverage(ax, report, curves, budget):
    ax.set(xlim=(0, budget) if budget else None, ylim=(0, 105), yticks=(0, 25, 50, 75, 95),
           xlabel='自主探索时间（仿真秒）', ylabel='质量有效覆盖率（%）')
    ax.axhline(95, color='#7C8590', linewidth=.8)
    ax.grid(axis='y', alpha=.18)
    if report is None:
        note(ax, '计划缺少此臂')
        return
    missing = []
    for name, (label, color, style) in VIEWS.items():
        state = report['coverage'][name]['status']
        if state != 'available':
            missing.append(label + {'partial': '部分缺测', 'unavailable': '缺测',
                                    'no_quality_valid_samples': '无有效样本'}[state])
        if name not in curves:
            continue
        times, values = curves[name]
        ax.plot(times, [100 * v for v in values], color=color, linestyle=style,
                linewidth=1.45, marker='.', markersize=1.5)
        t95 = report['t95_sim_s']
        if name == 'central_merged' and t95 is not None:
            hit = next((v for t, v in zip(times, values) if abs(t - t95) <= 1e-6 and v >= .95), None)
            if hit is None:
                missing.append('T95 对应的中央样本缺测')
            else:
                ax.scatter([t95], [100 * hit], color=color, edgecolor='white', s=39, zorder=5)
    if len(missing) == 3 and not curves:
        missing = ['三种覆盖率曲线均缺测']
    if missing:
        note(ax, '\n'.join(missing))
    activation = report['navigation_transport']['shared_activation_elapsed_sim_s']
    if activation is not None:
        ax.axvline(activation, color='#A2ABB1', linewidth=.8, linestyle='--', zorder=0)


def plot_trajectories(ax, report, tracks, overlay, overlay_issue):
    ax.set(xlabel='Gazebo x（米）', ylabel='Gazebo y（米）', aspect='equal')
    if overlay is not None:
        obstacles, (xmin, ymin, xmax, ymax) = overlay
        ax.imshow(obstacles, cmap=matplotlib.colors.ListedColormap(['#F5F7F8', '#687781']),
                  interpolation='nearest', extent=(xmin, xmax, ymin, ymax), origin='lower')
    if report is None:
        note(ax, '计划缺少此臂')
        return
    warnings = ['墙体底图缺测'] if overlay_issue else []
    window = report['actual_window']
    missing = []
    for robot, color in ROBOTS.items():
        track = tracks.get(robot)
        if not track:
            missing.append(robot)
            continue
        xs, ys = [], []
        previous = track[0][0]
        for time, x, y in track:
            if time - previous > .21:  # Gazebo model-state sampling is nominally 10 Hz.
                xs.append(math.nan)
                ys.append(math.nan)
            xs.append(x)
            ys.append(y)
            previous = time
        ax.plot(xs, ys, color=color, linewidth=1.25, marker='.', markersize=1.4)
        ax.scatter([xs[0], xs[-1]], [ys[0], ys[-1]], marker='o', s=[18, 25],
                   facecolors=['white', color], edgecolors=color, zorder=4)
        if window and (track[0][0] - window[0] > .21 or window[1] - track[-1][0] > .21):
            warnings.append(f'{robot} 仅部分窗口')
    if missing:
        warnings.append('Gazebo 轨迹缺测 · ' + '、'.join(missing))
    if not window and tracks:
        warnings.append('自主窗口未知 · 显示全部实录')
    if report['trajectories']['malformed_rows']:
        warnings.append('轨迹含无法读取的记录')
    if warnings:
        note(ax, '\n'.join(warnings))


def plot_network(cases, heading, path):
    if not any(value is not None for report, _, _ in cases.values() for value in report['network'].values()):
        return False
    fig, axes = plt.subplots(1, 2, sharey=True, figsize=(9.5, 3), constrained_layout=True)
    fig.suptitle(f'{heading} · 实测业务交付', size=16, weight='bold')
    for axis, (key, (label, scale)) in zip(axes, NETWORK.items()):
        for i, arm in enumerate(ARMS):
            value = cases[arm][0]['network'][key] if arm in cases else None
            if value is None:
                axis.text(.04, i, '缺测', transform=axis.get_yaxis_transform(), va='center', color='#657783')
            else:
                axis.scatter(value * scale, i, s=28, color='#1D557F')
        axis.set(xlabel=label, yticks=range(len(ARMS)), yticklabels=ARMS, ylim=(3.5, -.5))
        axis.set_xlim(left=0, right=103 if scale == 100 else None)
        axis.grid(axis='x', alpha=.18)
    save_figure(fig, path)
    return True


def save_figure(fig, path):
    fig.savefig(path, facecolor='white', dpi=165)
    plt.close(fig)


def journal_states(path):
    states = {}
    if path.is_file():
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                try:
                    record = json.loads(line)
                except json.JSONDecodeError:
                    # A live snapshot can end during an append.
                    print(f'Warning: unreadable entry in {path}', file=sys.stderr)
                    continue
                states[record['slot']] = record['state']
    return states


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True, help='Plan JSON with repository-relative slot paths')
    parser.add_argument('--output-directory', type=Path, required=True)
    args = parser.parse_args()
    plan = read_json(args.plan)
    groups = {}
    for slot in plan['slots']:
        arm = slot.get('experiment_condition') or slot['condition']
        arm = 'D0' if arm == 'A1' else arm
        group = groups.setdefault((slot['map'], slot['block']), {})
        if arm not in ARMS or arm in group:
            parser.error(f"{slot['id']}: unexpected or duplicate arm {arm} in its map/block")
        group[arm] = slot
    if not groups:
        parser.error('The plan has no slots')
    budget = number(plan.get('budget', {}).get('sim_budget'))
    journal = journal_states(args.plan.with_name('execution.jsonl'))

    sys.path.insert(0, str(REPO / 'workspace/src/multi_robot_exploration'))
    font = '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus': False, 'axes.spines.top': False,
                         'axes.spines.right': False})
    output = args.output_directory
    output.mkdir(parents=True, exist_ok=True)
    summaries = []
    for index, ((map_name, block), slots) in enumerate(groups.items(), 1):
        cases = {arm: read_case(slot, journal.get(slot['id'])) for arm, slot in slots.items()}
        suffix = '' if len(groups) == 1 else f'-{index:02d}'
        files = {name: f'{name}{suffix}.png' for name in ('coverage', 'trajectories', 'network')}
        heading = f'{map_name} · 区组 {block}'
        fig_c, cov_axes = panels(f'{heading} · 覆盖率', [
            Line2D([], [], color=color, linestyle=style, label=label)
            for label, color, style in VIEWS.values()] + [
            Line2D([], [], color='#A2ABB1', linestyle='--', label='共享导航图启用')])
        fig_t, traj_axes = panels(f'{heading} · Gazebo 实测轨迹', [
            Line2D([], [], color=color, label=robot) for robot, color in ROBOTS.items()] + [
            Line2D([], [], marker='o', markeredgecolor='#43546A', color='none', markerfacecolor='white',
                   label='首点'), Line2D([], [], marker='o', color='none', markerfacecolor='#43546A',
                                         markeredgecolor='#43546A', label='末点')])
        overlays = {}
        for arm, cov, traj in zip(ARMS, cov_axes, traj_axes):
            report, curves, tracks = cases.get(arm, (None, {}, {}))
            label = arm
            overlay, issue = None, None
            if report is not None:
                label += f" · {report['id']}\n{outcome_label(report, budget)}"
                scene_path = REPO / slots[arm]['scene_relative_repo']
                if scene_path not in overlays:
                    overlays[scene_path] = read_evidence(scene_path, world_overlay)
                overlay, issue = overlays[scene_path]
                report['trajectories']['wall_overlay_issue'] = issue
            cov.set_title(label)
            traj.set_title(label)
            plot_coverage(cov, report, curves, budget)
            plot_trajectories(traj, report, tracks, overlay, issue)
        save_figure(fig_c, output / files['coverage'])
        save_figure(fig_t, output / files['trajectories'])
        if not plot_network(cases, heading, output / files['network']):
            files['network'] = None
        summaries.append(dict(map=map_name, block=block, figures=files,
                              arms={arm: cases[arm][0] if arm in cases else None for arm in ARMS}))
    (output / 'trial-summary.json').write_text(json.dumps(
        dict(plan=str(args.plan.resolve()), budget_sim_s=budget, groups=summaries),
        ensure_ascii=False, allow_nan=False, indent=2) + '\n', encoding='utf-8')
    print(output / 'trial-summary.json')


if __name__ == '__main__':
    main()
