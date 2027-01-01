"""Within-platform effects from the primary orders in study/report.py's snapshot."""
import csv
from pathlib import Path
from statistics import fmean
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
sys.path.insert(0, str(REPO))
from tools.tb_wifi.design import restricted


# Each side is the schedule's (stage, condition), in control then treatment order.
CONTRASTS = [
    ('上行地图延时 0 → 5 秒', ('map-delay', 'map+0'), ('map-delay', 'map+5')),
    ('单 AP 常规 → 同频竞争', ('single', 'good'), ('single', 'load:240')),
    ('单 AP 常规 → 短时遮挡', ('single', 'good'), ('single', 'burst')),
    ('双 AP 保留原链路 → 遮挡并切换', ('dual', 'dual'), ('dual', 'roam')),
    ('常规网络，加压缩', ('single', 'good'), ('compression', 'good')),
    ('同频竞争，加压缩', ('single', 'load:240'), ('compression', 'load:240')),
    ('常规网络，压缩后再减发', ('feedback', 'good-compact'), ('feedback', 'good-light')),
    ('同频竞争，压缩后再减发', ('feedback', 'load:240-compact'), ('feedback', 'load:240-light')),
]
METRICS = ('restricted_s', 'mr3_mbps', 'tcp_p95_ms')


def pairs(rows):
    blocks = {}
    for row in rows:
        if row['stage'] == 'maps':
            continue
        group = blocks.setdefault((row['platform'], row['case'], row['seed']), {})
        key = row['stage'], row['condition']
        if key in group or float(row['period_s']) != 5:
            raise ValueError(f"Expected one primary 5 s order per condition: {row['task']}")
        group[key] = row

    for name, a, b in CONTRASTS:
        for (platform, case, seed), group in sorted(blocks.items()):
            control, treatment = group[a], group[b]
            valid = all(r.get('qualified') == 'True' for r in (control, treatment))
            pending = any(r['outcome'] in ('busy', 'pending') for r in (control, treatment))
            pair = dict(contrast=name, platform=platform, case=case, seed=seed, qualified=valid, pending=pending)
            for side, r in (('control', control), ('treatment', treatment)):
                for field in ('task', 'stage', 'condition', 'outcome'):
                    pair[f'{side}_{field}'] = r[field]
                qualified = r.get('qualified') == 'True'
                pair[f'{side}_T98_s'] = r.get('T98_s') if qualified else None
                pair[f'{side}_restricted_s'] = restricted(r) if qualified else None
                pair[f'{side}_mr3_mbps'] = (8e-6 * float(r['mr3_bytes']) / float(r['window_s'])
                                            if qualified and r.get('mr3_bytes') else None)
                pair[f'{side}_tcp_p95_ms'] = (float(r['tcp_p95_ms'])
                                              if qualified and r.get('tcp_p95_ms') else None)
            for metric in METRICS:
                before, after = pair[f'control_{metric}'], pair[f'treatment_{metric}']
                pair['delta_'+metric] = after - before if before is not None and after is not None else None
            yield pair


def summary(paired):
    for name, *_ in CONTRASTS:
        for platform in ('ROSOrin', 'Waffle'):
            group = [r for r in paired if r['contrast'] == name and r['platform'] == platform]
            valid = [r for r in group if r['qualified']]
            result = dict(contrast=name, platform=platform, planned=len(group), qualified=len(valid),
                          pending=sum(r['pending'] for r in group))
            for side in ('control', 'treatment'):
                result[side+'_hits'] = sum(r[side+'_outcome'] == 'reached' for r in valid)
            for metric in METRICS:
                observed = [p for p in valid if p['delta_'+metric] is not None]
                result[metric+'_n'] = len(observed)
                for side in ('control', 'treatment', 'delta'):
                    key = side+'_'+metric
                    result[key] = round(fmean(r[key] for r in observed), 6) if observed else None
            yield result


def table(results):
    yield '# 三车仿真通信对照'
    yield ''
    yield '各平台按同图、同种子、5 秒派单周期配对，仅统计两侧均合格的首轮工单。每对等权，差值为右侧减左侧。'
    yield ''
    yield '| 对照 → 处理 | 平台 | 合格对 / 计划 | 达到 T98 的轮数 | 平均限制用时（秒） | 用时差（秒） | MR3 差（Mbit/s） | TCP P95 差（毫秒） |'
    yield '|---|---|---:|---:|---:|---:|---:|---:|'
    for row in results:
        n = row['qualified']
        hits = f"{row['control_hits']} → {row['treatment_hits']}" if n else '—'
        times = f"{row['control_restricted_s']:.2f} → {row['treatment_restricted_s']:.2f}" if n else '—'
        pending = f"（待结算 {row['pending']}）" if row['pending'] else ''
        cells = [row['contrast'], row['platform'], f"{n}/{row['planned']}{pending}", hits, times]
        for metric in METRICS:
            count = row[metric+'_n']
            suffix = f'（{count} 对）' if count != n else ''
            cells.append(f"{row['delta_'+metric]:+.3f}{suffix}" if count else '—')
        yield '| ' + ' | '.join(cells) + ' |'
    yield ''
    yield '从自主探索开始计时。合格满窗未达 T98 的限制用时记 120 秒，原始 T98 留空。未结算、工程失败和保护停止不参与均值。'
    yield ''
    yield 'MR3 取每轮自主窗口三车上下行业务总比特数除以窗口秒数。TCP P95 取每轮准入至 TCP 收件延时的第 95 百分位。仅比较两侧都有记录的对，缺失记为 —。'
    yield ''
    yield '两平台的合格样本可能不同。压缩与减发分别取自独立批次，闭环流量差还受路线和运行时长影响。'
    yield ''
    yield '[逐对工单与结果](effect-pairs.csv) · [汇总数据](effects.csv) · [全部工单状态](results.csv)'


def main():
    with (HERE / 'results.csv').open() as stream:
        paired = list(pairs(csv.DictReader(stream)))
    results = list(summary(paired))
    for filename, rows in (('effect-pairs.csv', paired), ('effects.csv', results)):
        with (HERE / filename).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    (HERE / 'effects.md').write_text('\n'.join(table(results)) + '\n')


if __name__ == '__main__':
    main()
