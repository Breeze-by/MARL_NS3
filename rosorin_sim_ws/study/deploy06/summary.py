"""Compare complete release matrices with their paired 05 field cases."""
from collections import Counter
import csv
from pathlib import Path
from statistics import median
import sys

HERE=Path(__file__).resolve().parent
PROFILES={'nominal':'常规','mild':'轻扰动','combo':'组合扰动'}


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def report(batch):
    plan=rows(HERE/(batch+'.csv'))
    baseline={r['id'][6:]:r for r in rows(HERE.parent/'deploy05/deployments.csv') if r['id'].startswith('field-')}
    actual={r['id']:r for r in rows(HERE/(batch+'-results.csv'))}
    if len(actual)!=len(plan) or sorted(baseline)!=sorted(p['name'][len(batch)+1:] for p in plan):
        raise ValueError('Incomplete or unmatched comparison')
    data=[actual[p['name']] for p in plan]
    for r in data:
        old=baseline[r['id'][len(batch)+1:]]
        for k in ('profile','slot','budget_s','fault','seed','wifi_seed'):
            if old.get(k) and r.get(k) and old[k]!=r[k]:
                raise ValueError((r['id'],k,old[k],r[k]))
    data.sort(key=lambda r:(list(PROFILES).index(r['profile']),r['slot']))
    lines=[f'# 三车联合验收 · {batch}\n',
           f'[预定工单]({batch}.csv) · [完整字段]({batch}-results.csv) · [上一轮对照](../deploy05/deployments.csv)\n',
           '| 组别 | 工程及 T98 | 自主结束 | 结束证据和覆盖达标 | 控制守时 | 实停 ≤10 cm | 严格通过 |',
           '|---|---:|---:|---:|---:|---:|---:|']
    def count(group,prop):
        return f'{sum(prop(r) for r in group)}/{len(group)}'
    def ok(r,k):
        return r.get(k)=='True'
    def number(r,k):
        return int(r.get(k) or 0)
    def group_row(name,group,strict):
        values=[count(group,lambda r:ok(r,'qualified') and bool(r.get('T98_s'))),
                count(group,lambda r:r.get('reason')=='frontiers_exhausted'),
                count(group,lambda r:ok(r,'finish_supported')),
                count(group,lambda r:ok(r,'control_timely')),
                f"{sum(number(r,'within_10cm') for r in group)}/{sum(number(r,'successes') for r in group)}",
                count(group,lambda r:ok(r,strict))]
        lines.append('| '+' | '.join([name,*values])+' |')
    for profile,name in PROFILES.items():
        group_row(name,[r for r in data if r['profile']==profile],'strict06')
    group_row('本批合计',data,'strict06')
    group_row('原 field',list(baseline.values()),'strict_deployment')
    lines.extend(['','超时、受阻、启动失败均留在分母。成功停点包括回撤，取消、中止和旋转单列于原始记录。额外的时钟和快照检查只在本批启用。','',
                  '| 组别 | 工单 | 结束原因 | 用时 s | T98 s | 停点 | 同步步 | RTF | 严格验收未过项 |',
                  '|---|---|---|---:|---:|---:|---:|---:|---|'])
    for r in data:
        n=r['id']
        def fmt(k):
            return f'{float(r[k]):.2f}' if r.get(k) else '—'
        failures=r.get('rejections') or r.get('failures') or '通过'
        stop=r.get('reason') or '未启动'
        steps=r.get('native_steps') if ok(r,'sync_verified') else '未验证'
        t98=fmt('T98_s') if ok(r,'qualified') else '—'
        lines.append(f"| {PROFILES[r['profile']]} | [{r['slot'].upper()}]({n}/joint-audit.json) | {stop} | "
                     f"{fmt('duration_s')} | {t98} | {number(r,'within_10cm')}/{number(r,'successes')} | "
                     f"{steps} | {fmt('actual_rtf')} | {failures} |")
    (HERE/(batch+'.md')).write_text('\n'.join(lines)+'\n')
    for key in ('qualified','sil_verified','sync_verified','full_quality','control_timely','decision_timely','finish_supported','strict_deployment','strict06'):
        print(key,count(data,lambda r:ok(r,key)))
    for key in ('native_steps','expected_steps','cycles','host_late','missed','goals','successes','within_10cm','obsolete','unapplied_window'):
        print(key,sum(number(r,key) for r in data))
    for k in ('max_gateway_lag_ms','max_wait_ms','actual_rtf','max_error_m','max_scan_wait_us','max_raster_us'):
        values=[float(r[k]) for r in data if r.get(k)]
        if values:
            print(k,min(values),median(values),max(values))
    print(Counter(r.get('reason') for r in data))
    print('\n'.join(lines[4:9]))


if __name__=='__main__':
    report(sys.argv[1])
