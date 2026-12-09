"""Replace the public-facing report once the five-block experiment closes."""

import argparse
import json
import os
from pathlib import Path
from statistics import mean, stdev
import subprocess
import sys
import time


TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
OUTPUT = REPO / 'results/navigation-stage-v2-communication'
ARMS = ('A0', 'D0', 'D500', 'B')
BUDGET = 120.0


def read(path):
    return json.loads(path.read_text())


def relative_link(path):
    return os.path.relpath(path, OUTPUT)


def display(value, precision=2):
    return '—' if value is None else f'{value:.{precision}f}'


def series(values):
    vals = [value for value in values if value is not None]
    if not vals:
        return '—'
    if len(vals) == 1:
        return f'{vals[0]:.2f}（n=1）'
    return f'{mean(vals):.2f} ± {stdev(vals):.2f}（n={len(vals)}）'


def load_run(slot, journal, measured):
    outcome = journal.get(slot['id'], {})
    path = REPO / slot['row_result_relative_repo']
    if not path.is_file():
        return dict(t95=None, score=None, coverage=None, qualified=False, row={},
                    status=outcome.get('state', '未知'), path=None, witness=None)
    row = read(path)
    witness_path = path.with_name('runtime-witness.json')
    witness = read(witness_path) if witness_path.is_file() else None
    qualified = measured['full_qualified']
    t95 = measured['t95_sim_s']
    score = measured['restricted_time_sim_s']
    coverage = measured['last_valid_coverage'] if qualified else None
    status = {'reached': '达标', 'miss': '完整窗口未达'}.get(
        measured['outcome'], measured['batch_classification'] or outcome.get('state', '未知'))
    return dict(t95=t95, score=score, coverage=coverage, qualified=qualified,
                status=status, row=row, path=path, witness=witness)


def average_network(data, arm, key):
    vals = [runs[arm]['row'].get(key) for runs in data.values()
            if runs[arm]['qualified'] and runs[arm]['row'].get('measurement_valid') is True]
    return series(vals)


def flow_counts(data, arm, flow_ids):
    delivered = captured = n = 0
    for runs in data.values():
        item = runs[arm]
        if not item['qualified'] or item['witness'] is None:
            continue
        nav = item['witness']['navigation_transport']
        flows = [flow['delivery'] for flow in nav['shared_navigation_native_wire_cohorts']
                 if flow['flow'] in flow_ids]
        if len(flows) != len(flow_ids):
            continue
        n += 1
        delivered += sum(flow['status_counts'].get('DELIVERED_OBSERVED', 0) for flow in flows)
        captured += sum(flow['denominator'] for flow in flows)
    return f'{delivered:,}/{captured:,}（{n} 轮）' if n else '—'


def block_table(grouped, data):
    out = [
        '| 配对组 | Gazebo / ns-3 种子 | A0 | D0 | D500 | B |',
        '| --- | --- | ---: | ---: | ---: | ---: |',
    ]
    for block, slots in grouped.items():
        first = slots['A0']
        cells = [str(block), f"{first['physics_seed']} / {first['native_rng_seed']}"]
        for arm in ARMS:
            run = data[block][arm]
            value = display(run['t95']) if run['t95'] is not None else run['status']
            cells.append(value if run['path'] is None else f"[{value}]({relative_link(run['path'])})")
        out.append('| ' + ' | '.join(cells) + ' |')
    return out


def format_report(plan_path, group, data, journal, files):
    n_blocks = len(group)
    full = sum(run['qualified'] for runs in data.values() for run in runs.values())
    hit = sum(run['t95'] is not None for runs in data.values() for run in runs.values())
    started = sum(row['state'] == 'HOST_STARTED' for row in journal)
    paragraphs = [
        '# 阶段导航底座 v2 四路通信测试',
        '',
        f'**宽门房间执行 {n_blocks} 组计划配对，得到 {full} 个合格完整窗口，其中 {hit} 个达到中央 T95。** '
        f'执行记录共 {started} 次物理启动。每组按同一物理和网络种子运行 A0、D0、D500、B。',
        '',
        '[定版导航](../../docs/releases/navigation-stage-v2.0.0.md) · '
        '[宽门房间和起点](../../inputs/scenes/navigation-stage-v1/rooms6101-wide-v1.json) · '
        f'[逐轮结果索引]({relative_link(plan_path)}) · '
        '[执行记录](../../local-runs/stage-v2-transport-five/execution.jsonl) · '
        '[上一批接线验收](pilot.md)',
        '',
        '## 平均结果与逐轮 T95',
        '',
        '| 条件 | 达标 / 合格完整窗口 | 达标轮 T95 均值 ± 样本标准差（仿真秒） | 120 秒限制用时均值 ± 样本标准差（仿真秒） | 末次中央有效覆盖均值（%） |',
        '| --- | ---: | ---: | ---: | ---: |',
    ]
    for arm in ARMS:
        runs = [runs[arm] for runs in data.values()]
        times = [r['t95'] for r in runs]
        scores = [r['score'] for r in runs]
        coverage = [100*r['coverage'] for r in runs if r['coverage'] is not None]
        paragraphs.append(f"| {arm} | {sum(t is not None for t in times)}/{sum(r['qualified'] for r in runs)} | "
                          f"{series(times)} | {series(scores)} | {display(mean(coverage) if coverage else None)} |")
    paragraphs += [
        '',
        'T95 是中央融合地图首个质量有效且覆盖达到 95% 的实际样本时间。完整窗口内未达时，实际 T95 记为未达，'
        '仅在计算 120 秒限制用时时按 120 仿真秒计。启动失败、提前停机和缺测轮保留原状态。',
        '',
        *block_table(group, data),
        '',
    ]
    if files.get('coverage'):
        paragraphs += [f"![各条件逐种子中央覆盖率和平均曲线]({files['coverage']})", '']
    if files.get('t95'):
        paragraphs += [f"![同种子中央 T95 和窗口限制完成用时]({files['t95']})", '']
    paragraphs += [
        '## 同种子配对差值',
        '',
        '使用窗口限制用时。正值表示前一种条件耗时更长，配对仅使用两侧均有完整可评价窗口的种子。',
        '',
        '| 对照 | 差值均值 ± 样本标准差（仿真秒） | 前者较慢／较快／相同 |',
        '| --- | ---: | ---: |',
    ]
    for arm, reference in (('D0', 'A0'), ('D500', 'D0'), ('B', 'D0'), ('B', 'A0')):
        deltas = [runs[arm]['score'] - runs[reference]['score'] for runs in data.values()
                  if runs[arm]['score'] is not None and runs[reference]['score'] is not None]
        directions = (sum(x > 0 for x in deltas), sum(x < 0 for x in deltas), sum(x == 0 for x in deltas))
        paragraphs.append(f"| {arm} − {reference} | {series(deltas)} | {' / '.join(map(str, directions))} |")
    paragraphs += [
        '',
        'D500−D0 衡量同一代理增加 500 真实毫秒持留后的变化。B−D0 比较完整传输路径。'
        '结论适用于本地图和这组预登记种子，跨地图与具体射频因素需各自对照。',
        '',
        '## 业务投递和时延',
        '',
        '| 条件 | 三车融合图下行已匹配 / 捕获 | 三车 Nav2 路径上行已匹配 / 捕获 | '
        'FIFO 持留均值的轮间均值 ± SD（真实毫秒） | 发布至中央收件 P95 的轮间均值 ± SD（真实毫秒） | '
        'ns-3 原生入口至收件 P95 的轮间均值 ± SD（仿真毫秒） |',
        '| --- | ---: | ---: | ---: | ---: | ---: |',
    ]
    for arm in ARMS:
        maps = flow_counts(data, arm, {33, 53, 73}) if arm != 'A0' else '同域 DDS'
        paths = flow_counts(data, arm, {34, 54, 74}) if arm != 'A0' else '同域 DDS'
        fifo = average_network(data, arm, 'injected_hold_mean_wall_ms')
        wall = average_network(data, arm, 'source_to_hq_p95_wall_ms')
        native = average_network(data, arm, 'native_service_p95_sim_ms')
        paragraphs.append(f'| {arm} | {maps} | {paths} | {fifo} | {wall} | {native} |')
    paragraphs += ['',
                   '跨域计数基于网关捕获和实际目的端发布。B 的原生收件统计使用匹配到的 ns-3 记录。'
                   '各列沿用各自的时钟和样本定义。', '']
    if files.get('network'):
        paragraphs += [f"![各条件实测业务收件和时延]({files['network']})", '']
    paragraphs += [
        '## 仿真配置与交付路径',
        '',
        '在宽门隔断房间保持三机分散起点、阶段导航 v2、确定性简单规则和 120 仿真秒自主预算。'
        '四种条件共同使用已定版的 SLAM、Nav2、同拍路线协调和安全保护。'
        '每组使用独立种子，按预先登记的次序串行运行。',
        '',
        '```mermaid',
        'flowchart LR',
        '    R["机器人侧 · SLAM / Nav2"] <--> A["A0 · ROS 2 DDS 直连"] <--> C["中央 · 融合地图 / 确定性选点"]',
        '    R <--> D0["D0 · 跨域 FIFO 代理"] <--> C',
        '    R <--> D5["D500 · 同一代理，每向持留 500 真实毫秒"] <--> C',
        '    R <--> B["B · 跨域网关与 ns-3 TCP / Wi-Fi"] <--> C',
        '```',
        '',
    ]
    failures = [row for row in journal if row['state'] in
                ('ENGINEERING_OR_EVIDENCE_FAILURE', 'PRE_AUTONOMY_INFRASTRUCTURE_FAULT',
                 'TASK_EARLY_STOP', 'VALID_WINDOW_POSTSTOP_EXIT_FAILURE')]
    if failures:
        paragraphs += ['另保留以下未通过工程验收的启动或工单，详见执行记录。', '']
        paragraphs.extend(f"- `{row['slot']}` · `{row['state']}`" for row in failures)
        paragraphs.append('')
    if files.get('summary'):
        paragraphs += [f"[机器可读汇总]({files['summary']})", '']
    return '\n'.join(paragraphs)


def wait_for_batch(plan_path, pid):
    """Watch the existing batch without owning or changing its processes."""
    process = Path(f'/proc/{pid}/cmdline')
    while True:
        state = read(plan_path)['batch_state']
        if state == 'COMPLETE':
            return
        if state == 'BLOCKED':
            raise RuntimeError('Batch is blocked. The existing report remains available.')
        if not process.exists() or b'batch.py' not in process.read_bytes():
            raise RuntimeError('Batch process exited without confirming closure.')
        time.sleep(25)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--wait-for-pid', type=int)
    args = parser.parse_args()
    plan_path = args.plan.resolve()
    if args.wait_for_pid is not None:
        wait_for_batch(plan_path, args.wait_for_pid)
    plan = read(plan_path)
    if plan['batch_state'] != 'COMPLETE':
        raise RuntimeError('The complete batch result is required before replacing the report.')
    journal = [json.loads(line) for line in (TASK / 'execution.jsonl').read_text().splitlines()]
    states = {row['slot']: row for row in journal}
    group = {}
    for slot in plan['slots']:
        arm = slot['experiment_condition']
        slots = group.setdefault(slot['block'], {})
        if arm in slots:
            raise ValueError(f'Duplicate selected slot for {slot["block"]}/{arm}')
        slots[arm] = slot
    if len(group) < 5 or any(set(slots) != set(ARMS) for slots in group.values()):
        raise ValueError('Expected at least five planned four-arm blocks')
    figures_dir = OUTPUT / 'five-seed'
    subprocess.run([sys.executable, '-B', str(TASK / 'plot_multi.py'), '--plan', str(plan_path),
                    '--output-directory', str(figures_dir), '--transport-plot'], check=True, cwd=REPO)
    files = dict(coverage='five-seed/coverage.png', t95='five-seed/paired-t95.png',
                 network='five-seed/transport.png' if (figures_dir/'transport.png').is_file() else None,
                 summary='five-seed/multi-summary.json')
    for filename in filter(None, files.values()):
        if not (OUTPUT / filename).is_file():
            raise FileNotFoundError(filename)
    summary = read(OUTPUT / files['summary'])
    if summary['status'] != 'complete':
        raise RuntimeError('An incomplete analysis needs review before report replacement.')
    only_map, = summary['maps'].values()
    measured = {row['id']: row for arm in only_map['arms'].values() for row in arm['runs']}
    data = {block: {arm: load_run(slot, states, measured[slot['id']]) for arm, slot in slots.items()}
            for block, slots in group.items()}
    report = format_report(plan_path, group, data, journal, files)
    pending = OUTPUT / '.report.pending'
    pending.write_text(report)
    pending.replace(OUTPUT / 'README.md')
    print(OUTPUT / 'README.md')


if __name__ == '__main__':
    main()
