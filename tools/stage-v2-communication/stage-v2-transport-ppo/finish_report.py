"""Publish the completed matched batches at the existing report address."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import shutil
from statistics import mean, stdev
import subprocess
import sys
import time

TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
OUTPUT = REPO / 'results/navigation-stage-v2-communication'
FIGDIR = OUTPUT / 'policy-comparison'
ANALYSIS = TASK / 'comparison-analysis'
SIMPLE = TASK.with_name('stage-v2-transport-five') / 'RESULTS_PLAN.json'
PPO = TASK / 'RESULTS_PLAN.json'
POLICIES = {'simple': '简单规则', 'ppo': '固定 PPO'}
ARMS = ('A0', 'D0', 'D500', 'B')
ROBOTS = ('tb1', 'tb2', 'tb3')


def read(path):
    return json.loads(Path(path).read_text())


def link(path, title):
    return f'[{title}]({os.path.relpath(path, OUTPUT)})'


def num(value):
    return '—' if value is None else f'{value:.2f}'


def stats(values):
    vals = [value for value in values if value is not None]
    return dict(n=len(vals), mean=mean(vals) if vals else None, sd=stdev(vals) if len(vals) > 1 else None)


def span(s):
    if s['n'] == 0:
        return '—'
    deviation = f" ± {s['sd']:.2f}" if s['n'] > 1 else ''
    return f"{s['mean']:.2f}{deviation}（n={s['n']}）"


def table(headers, rows):
    return ['| ' + ' | '.join(headers) + ' |', '| ' + ' | '.join('---' for _ in headers) + ' |',
            *['| ' + ' | '.join(str(value) for value in row) + ' |' for row in rows], '']


def travel_text(run, window):
    return ' / '.join(num(run['travel'][window][robot]['distance_m']) for robot in ROBOTS)


def hit_text(run):
    if run['outcome'] == 'reached':
        return num(run['t95_sim_s'])
    return '未达' if run['outcome'] == 'miss' else run['batch_classification'] or '未知'


def transport_totals(runs, flow_ids):
    matched = captured = counted = 0
    for run in runs:
        path = Path(run['row_result']).with_name('navigation-transport.json')
        if not path.is_file():
            continue
        flows = [line['delivery'] for line in read(path)['shared_navigation_native_wire_cohorts']
                 if line['flow'] in flow_ids]
        if len(flows) == len(flow_ids):
            counted += 1
            matched += sum(line['status_counts'].get('DELIVERED_OBSERVED', 0) for line in flows)
            captured += sum(line['denominator'] for line in flows)
    return f'{matched:,}/{captured:,}（{counted} 轮）' if counted else '—'


def build_report(summary):
    data = {(run['block'],run['arm'],run['policy']):run for run in summary['runs']}
    blocks = sorted({key[0] for key in data})
    if len(data) != 40 or len(blocks) != 5:
        raise RuntimeError('The report requires all 40 planned comparison entries.')
    outcomes = Counter(run['outcome'] for run in data.values())
    simple_attempts, ppo_attempts = (len(read(path)['attempts']) for path in (SIMPLE,PPO))
    text = [
        '# 阶段导航底座 v2 四路通信测试｜简单规则与固定 PPO', '',
        f'**五组种子、四种通信条件、两种选点，共 40 个计划窗口。合格完整窗口 {summary["counts"]["full_qualified"]} 个，'
        f'达标 {outcomes["reached"]} 轮、完整窗口未达 {outcomes["miss"]} 轮、未知 {outcomes["unknown"]} 轮。** '
        f'简单规则与 PPO 的实际物理启动分别为 {simple_attempts} 次和 {ppo_attempts} 次。', '',
        '两批逐组匹配宽门房间、三车起点、Gazebo 与 ns-3 种子、四路执行顺序、阶段导航 v2 和 120 仿真秒窗口。'
        'PPO 使用定版 v1.1.0 权重进行确定性 CPU 推理。两条策略使用相同候选、联合动作掩码、路线协调和机器人配置。'
        '简单规则整批先运行，PPO 随后按同序复跑，策略与批次时段相伴。结论限于这张图和本批种子。', '',
        ' · '.join([link(REPO/'docs/releases/navigation-stage-v2.0.0.md','导航定版'),link(SIMPLE,'简单规则逐轮索引'),
                   link(PPO,'PPO 逐轮索引'),link(OUTPUT/'simple-five.md','原简单规则报告'),link(OUTPUT/'pilot.md','接线验收')]), '',
        '## 中央覆盖与达标时间', '',
        'T95 取中央融合图首个质量有效且覆盖达到 95% 的实际样本。完整窗口未达时，仅在窗口限制用时中赋 120 仿真秒。'
        '工程失败、提前结束和缺测保留原分类。± 表示样本标准差。', '',
    ]
    timing, deltas = [], []
    for arm in ARMS:
        a = summary['arms'][arm]
        row = [arm]
        for policy in POLICIES:
            s = a[policy]
            values = [100*data[b,arm,policy]['last_valid_coverage'] for b in blocks
                      if data[b,arm,policy]['full_qualified'] and data[b,arm,policy]['last_valid_coverage'] is not None]
            row.extend([f"{s['counts']['reached']}/{s['counts']['full_qualified']}",
                        span(s['t95_reached_only']), num(mean(values) if values else None)])
        timing.append(row)
        d = a['paired']['restricted_delta']
        deltas.append([arm,span(a['simple']['restricted_time']),span(a['ppo']['restricted_time']),span(d),
                       f"{d['ppo_slower']} / {d['ppo_faster']} / {d['ties']}"])
    text += table(['条件','简单规则达标','简单规则 T95（仿真秒）','简单规则末覆盖（%）',
                   'PPO 达标','PPO T95（仿真秒）','PPO 末覆盖（%）'],timing)
    text += ['按同种子、同链路配对。窗口限制用时的差为正时，表示 PPO 用时更长。', '']
    text += table(['条件','简单规则限制用时','PPO 限制用时','PPO − 简单规则（仿真秒）','PPO 较慢／较快／相同'],deltas)
    text += ['![同条件两种策略的覆盖率曲线](policy-comparison/coverage.png)', '',
             '![同种子两种策略的达标用时](policy-comparison/paired-t95.png)', '',
             '## 三台机器人的实际运动距离', '',
             '用 Gazebo 实测平面坐标累加相邻轨迹点间的距离，分别统计完整 120 秒与首次中央 T95 前的路程。'
             '相邻观测包围窗口边界时插值，超出观测范围的部分留空。'
             '用每轮最短路程识别参与最少的机器人，长路程也可能包含绕行或重复探索。', '']
    for window,title in [('before_t95','达标前'),('full_window','完整自主窗口')]:
        rows = []
        for arm in ARMS:
            for policy,name in POLICIES.items():
                t = summary['arms'][arm][policy]['travel'][window]
                rows.append([arm,name,*(span(t['robots'][r]) for r in ROBOTS),
                             span(t['per_run_minimum']),num(t['per_run_minimum']['min'])])
        text += [f'### {title}（米）','']
        text += table(['条件','选点','tb1','tb2','tb3','每轮最短路程均值 ± SD','全组最短单车路程'],rows)
    text += ['![三台机器人逐轮路程和均值](policy-comparison/robot-travel.png)','',
             '## 40 轮逐轮证据','',
             '距离顺序为 tb1 / tb2 / tb3。T95 链接指向逐轮评价汇总。','']
    rows = []
    for b in blocks:
        for arm in ARMS:
            for policy,name in POLICIES.items():
                r = data[b,arm,policy]
                source = Path(r['row_result'])
                val = link(source,hit_text(r)) if source.is_file() else hit_text(r)
                rows.append([b,r['physics_seed'],arm,name,val,travel_text(r,'before_t95'),travel_text(r,'full_window')])
    text += table(['配对组','Gazebo 种子','条件','选点','T95（仿真秒）','达标前（m）','完整窗口（m）'],rows)
    text += ['## 同一策略下的通信对照','',
             'A0 为同域直连，D0 为本地 FIFO 代理，D500 在同一代理上每向持留 500 真实毫秒，B 走 ns-3 TCP/Wi-Fi。'
             'D500−D0 对照代理内持留，B−D0 对照整个传输路径。','']
    contrasts, wires = [], []
    for policy,name in POLICIES.items():
        for arm in ('D500','B'):
            matched = [(data[b,arm,policy]['restricted_time_sim_s'],data[b,'D0',policy]['restricted_time_sim_s']) for b in blocks]
            ds = [a-b for a,b in matched if a is not None and b is not None]
            contrasts.append([name,f'{arm} − D0',span(stats(ds)),
                              f'{sum(d>0 for d in ds)} / {sum(d<0 for d in ds)} / {sum(d==0 for d in ds)}'])
        for arm in ARMS:
            runs = [data[b,arm,policy] for b in blocks if data[b,arm,policy]['full_qualified']]
            obs = [read(run['row_result']) for run in runs]
            maps = '同域 DDS' if arm=='A0' else transport_totals(runs,{33,53,73})
            paths = '同域 DDS' if arm=='A0' else transport_totals(runs,{34,54,74})
            wires.append([arm,name,maps,paths,span(stats(r.get('source_to_hq_p95_wall_ms') for r in obs)),
                          span(stats(r.get('native_service_p95_sim_ms') for r in obs))])
    text += table(['选点','对照','差值（仿真秒）','较慢／较快／相同'],contrasts)
    text += ['### 实测导航业务投递','']
    text += table(['条件','选点','融合图下行 已匹配／捕获','Nav2 路径上行 已匹配／捕获',
                   '逐轮发布到中央收件 P95（真实毫秒）','逐轮 ns-3 原生收件 P95（仿真毫秒）'],wires)
    text += ['跨域匹配基于网关捕获和目的端实际发布。B 的原生收件使用 ns-3 实际记录。','',
             '```mermaid','flowchart LR',
             '    R["机器人侧 · SLAM / Nav2"] <--> A["A0 · ROS 2 DDS"] <--> C["中央 · 融合地图 / 简单规则或固定 PPO"]',
             '    R <--> D0["D0 · 跨域 FIFO"] <--> C',
             '    R <--> D5["D500 · 同一 FIFO，额外持留"] <--> C',
             '    R <--> B["B · ns-3 TCP/Wi-Fi"] <--> C','```','',
             ' · '.join([link(FIGDIR/'summary.json','机器可读对比结果'),link(TASK/'execution.jsonl','PPO 执行记录'),
                         link(SIMPLE.with_name('execution.jsonl'),'简单规则执行记录')]), '']
    return '\n'.join(text)


def wait_for_batch(pid):
    process = Path(f'/proc/{pid}')
    while (state := read(PPO)['batch_state']) == 'RUNNING':
        argv = (process/'cmdline').read_bytes().split(b'\0') if process.exists() else []
        cwd = (process/'cwd').resolve()
        if not any((cwd/os.fsdecode(word)).resolve() == TASK/'batch.py' for word in argv if word.endswith(b'/batch.py')):
            raise RuntimeError('PPO driver exited without a closed batch.')
        time.sleep(25)
    if state != 'COMPLETE':
        raise RuntimeError(f'Cannot replace the report with a batch in state {state}.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--wait-for-pid', type=int)
    parser.add_argument('--use-existing-analysis', action='store_true')
    args = parser.parse_args()
    if args.wait_for_pid is not None:
        wait_for_batch(args.wait_for_pid)
    if not args.use_existing_analysis:
        subprocess.run([sys.executable,'-B',str(TASK/'compare_policies.py'),'--simple-plan',str(SIMPLE),
                        '--ppo-plan',str(PPO),'--output-directory',str(ANALYSIS)],check=True,cwd=REPO)
    summary = read(ANALYSIS/'summary.json')
    if summary['mode'] != 'policy_comparison':
        raise RuntimeError('Only actual two-policy results may replace the report.')
    FIGDIR.mkdir(exist_ok=True)
    for filename in (*summary['figures'].values(), summary['coverage_grid_csv'], 'summary.json'):
        shutil.copy2(ANALYSIS/filename, FIGDIR/filename)
    pending = OUTPUT / '.policy-report.pending'
    pending.write_text(build_report(summary))
    pending.replace(OUTPUT/'README.md')
    print(OUTPUT/'README.md')


if __name__ == '__main__':
    main()
