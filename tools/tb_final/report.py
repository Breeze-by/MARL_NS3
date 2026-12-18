"""Read only closed Waffle attempts. No ROS, solver replay or bag access."""
import argparse
from collections import Counter, defaultdict
from itertools import combinations
from math import ceil
from pathlib import Path
from statistics import mean, median
from unittest.mock import patch

from tools.tb_compare import report as previous
from tools.tb_final.batch import ARMS as ORDER, REPO, lines, schedule

ARMS = tuple(code.upper() for code in ORDER)
CONTRASTS = tuple(combinations(ARMS, 2))
MAPS = dict(**previous.MAPS, o='错位房间', x='交叉走廊', h='开放厅', b='单车瓶颈',
            d='双环办公室', s='交错货架')
LAYERS = dict(repeat4='zwpr', extension4='oxhb', new2='ds')
SCOPES = dict(all=''.join(MAPS), after_o1=''.join(MAPS), **LAYERS, **{k:k for k in MAPS},
              **{'omit_'+k:''.join(MAPS).replace(k,'') for k in MAPS})
SAMPLES = ('paired', 'strict', 'common3', 'strict3')
PALETTE = ('#225c86','#ae5019','#087d70')


def collect(task):
    # Only the schedule and contrast list differ from the earlier Waffle audit.
    with patch.object(previous,'schedule',schedule):
        rows = list(previous.attempts(task))
    exits = (e for e in lines(task/'execution.jsonl') if e['state']=='HOST_EXITED')
    blocks = defaultdict(dict)
    for order, (row, event) in enumerate(zip(rows,exits,strict=True),1):
        if event['slot'] != row['identity']:
            raise ValueError(f"Wrong physical attempt at {order}: {event['slot']}")
        row.update(attempt=order, host_returncode=event['returncode'],
                   observer_returncode=event['observer_returncode'],
                   native_observer_returncode=event['native_observer_returncode'],
                   host_phase='before' if row['index'] <= 2 else 'during' if row['index']==3 else 'after',
                   layer=next(name for name,keys in LAYERS.items() if row['map'] in keys))
        if row['status']=='T95_REACHED':
            row['final_below_95'] = row['coverage_last'] < .95
        if not row['replaced']:
            blocks[row['block']][row['arm']] = row
    for group in blocks.values():
        for row in group.values():
            row.update(common3=all(g['eligible'] for g in group.values()),
                       strict3=all(g['strict'] for g in group.values()))

    with patch.object(previous,'CONTRASTS',CONTRASTS):
        pairs = list(previous.contrasts(blocks))
    for pair in pairs:
        pair['common3'] = pair.pop('common8')
        pair['strict3'] = blocks[pair['block']][pair['reference']]['strict3']
    return rows, blocks, pairs


def by_map(group):
    maps = defaultdict(list)
    for row in group:
        maps[row['map']].append(row)
    return maps


def in_scope(row, scope, keys):
    # Exclude all three arms together in the host-change sensitivity check.
    return row['map'] in keys and (scope != 'after_o1' or row['block'] != 'o1')


def summary(rows):
    for arm in ARMS:
        arm_rows = [r for r in rows if r['arm']==arm and not r['replaced']]
        for scope, keys in SCOPES.items():
            planned = [r for r in arm_rows if in_scope(r,scope,keys)]
            for sample in ('eligible','strict','common3','strict3'):
                group = [r for r in planned if r[sample]]
                observed = [r for r in group if r['status']=='T95_REACHED']
                result = dict(arm=arm, scope=scope, subset=sample, planned=len(planned), n=len(group),
                              hits=len(observed), unreached=len(group)-len(observed),
                              planned_hits=sum(r['status']=='T95_REACHED' for r in planned),
                              planned_ineligible=sum(not r['eligible'] for r in planned),
                              final_below_95=sum(r['final_below_95'] for r in observed))
                maps = by_map(group)
                result['missing_maps'] = ''.join(k for k in keys if k not in maps)
                if group:
                    times = sorted(r['limited_s'] for r in group)
                    rates = {k:mean(r['status']=='T95_REACHED' for r in v) for k,v in maps.items()}
                    result.update(hit_rate=len(observed)/len(group), worst_map_rate=min(rates.values()),
                                  worst_maps=''.join(k for k in keys if rates.get(k)==min(rates.values())),
                                  map_equal_rate=mean(rates.values()), limited_s=mean(times),
                                  map_equal_s=mean(mean(r['limited_s'] for r in v) for v in maps.values()),
                                  median_s=median(times), p90_s=times[ceil(.9*len(times))-1], max_s=times[-1],
                                  slowest_hit_s=max((r['T95_s'] for r in observed),default=None))
                    for key in ('coverage_last','T90_s','AUC','team_full_m','team_to_hit_m','stalls','wait'):
                        values = [r[key] for r in group if r[key] is not None]
                        result[key+'_n'] = len(values)
                        result[key] = mean(values) if values else None
                yield result


def effects(pairs):
    for ref, test in CONTRASTS:
        contrast = [p for p in pairs if p['reference']==ref and p['candidate']==test]
        for scope, keys in SCOPES.items():
            for sample in SAMPLES:
                group = [p for p in contrast if in_scope(p,scope,keys) and p[sample]]
                result = dict(reference=ref, candidate=test, scope=scope, subset=sample,n=len(group))
                if group:
                    outcomes = Counter((p['reference_status']=='T95_REACHED',
                                        p['candidate_status']=='T95_REACHED') for p in group)
                    diffs = [p['delta_limited_s'] for p in group]
                    maps = by_map(group)
                    result.update(both_hit=outcomes[True,True], reference_only=outcomes[True,False],
                                  candidate_only=outcomes[False,True], neither_hit=outcomes[False,False],
                                  faster=sum(d<0 for d in diffs), tied=diffs.count(0),
                                  slower=sum(d>0 for d in diffs), median_delta_s=median(diffs),
                                  missing_maps=''.join(k for k in keys if k not in maps),
                                  map_equal_delta_s=mean(mean(p['delta_limited_s'] for p in v)
                                                         for v in maps.values()))
                    for key in ('limited_s','coverage_last','AUC','team_full_m','team_to_hit_m','stalls','wait'):
                        valid = [p for p in group if p['delta_'+key] is not None]
                        result[key+'_n'] = len(valid)
                        if valid:
                            for prefix in ('reference_', 'candidate_', 'delta_'):
                                result[prefix+key] = mean(p[prefix+key] for p in valid)
                yield result


def plots(blocks, output):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    ink = '#17354a'
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'text.color':ink,'xtick.color':ink,'ytick.color':ink})
    fig, ax = plt.subplots(figsize=(14,8.2))
    fig.subplots_adjust(left=.155, right=.98, top=.76, bottom=.135)
    fig.text(.035,.935,'三车达到中央 95% 有效覆盖的用时',fontsize=20,weight='bold')
    fig.text(.035,.88,'每张图内，同一编号代表同一物理种子、同一起点。数字为仿真秒，越小越快。',fontsize=11)
    colors = LinearSegmentedColormap.from_list('time',['#c5ebdf','#f0f5f3','#ffcf9a'])
    for j, (arm, color) in enumerate(zip(ARMS,PALETTE)):
        ax.text(j*4+1.5,-1.36,arm+' + C0',ha='center',va='center',color=color,fontsize=13,weight='bold')
        for i,key in enumerate(MAPS):
            for k in range(4):
                x = j*4+k
                block = key+str(k+1)
                if block not in blocks:
                    text, fill = '—','#fafafa'
                else:
                    row = blocks[block][arm]
                    if row['eligible']:
                        hit = row['T95_s']
                        text = '未达' if hit is None else f'{hit:.2f}'
                        fill = '#f7b7a9' if hit is None else colors(hit/120.)
                        if not row['strict']:
                            text += ' *'
                    else:
                        text = {'CONTACT':'接触','NO_VALID_COVERAGE':'缺测',
                                'STARTUP_FAILURE':'启动失败','ENGINEERING_FAILURE':'工程失败'}[row['status']]
                        fill = '#e2e6eb'
                ax.add_patch(Rectangle((x-.5,i-.5),1,1,facecolor=fill,edgecolor='white',lw=1.8))
                ax.text(x,i,text,ha='center',va='center',fontsize=10)
    for xy in (3.5,7.5):
        ax.axhline(xy,color=ink,lw=1)
        ax.axvline(xy,color=ink,lw=1)
    ax.set(xlim=(-.5,11.5),ylim=(9.5,-.5),xticks=range(12),xticklabels=list('1234')*3,
           yticks=range(10),yticklabels=[f'{k}   {v}' for k,v in MAPS.items()])
    ax.xaxis.tick_top()
    ax.tick_params(length=0,pad=8)
    ax.spines[:].set_visible(False)
    fig.text(.035,.075,'横线分隔原四图、已有扩展图和两张全新图。— 表示未安排第 4 组。未达表示跑满 120 秒仍未达到 T95。',fontsize=10)
    fig.text(.035,.035,'* 表示接触监测存在缺口，不能确认全窗无接触。实际种子和运行顺序见协议。',fontsize=10)
    with (output/'t95.png').open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(1,2,figsize=(13,6),sharex=True,sharey=True)
    fig.subplots_adjust(left=.085,right=.97,top=.76,bottom=.18,wspace=.13)
    fig.text(.035,.92,'到这一时刻，多少轮已达到 T95？',fontsize=19,weight='bold')
    fig.text(.035,.855,'每幅图的三条曲线使用相同区组。向上跳变表示又有一轮首次达标，未达的窗口留在分母中。',fontsize=11)
    for ax, (sample,label) in zip(axes,(('common3','三方均可评价'),('strict3','三方均可评价且双源完整'))):
        shared = [g for g in blocks.values() if g[ARMS[0]][sample]]
        ax.set_title(f'{label}  ·  每套 {len(shared)} 轮',loc='left',fontsize=12,pad=12)
        for arm, color in zip(ARMS,PALETTE):
            times = sorted(g[arm]['T95_s'] for g in shared if g[arm]['T95_s'] is not None)
            frac = [100*i/len(shared) for i in range(1,len(times)+1)]
            ax.step([0,*times,120],[0,*frac,frac[-1] if frac else 0],where='post',lw=2,
                    color=color,label=f'{arm}    {len(times)}/{len(shared)}')
        ax.set(xlim=(0,120),ylim=(0,103),xticks=range(0,121,20),yticks=range(0,101,20))
        ax.grid(color='#dee5e9',lw=.6)
        ax.spines[['top','right']].set_visible(False)
        ax.legend(loc='lower right',frameon=False,fontsize=10)
    axes[0].set_ylabel('累计达标比例（%）',fontsize=11)
    fig.text(.5,.055,'自主开始后的仿真秒数',ha='center',fontsize=11)
    with (output/'completion.png').open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)


def report(task, output):
    rows, blocks, pairs = collect(task)
    output.mkdir(parents=True,exist_ok=True)
    previous.save(output/'attempts.csv',rows)
    previous.save(output/'summary.csv',list(summary(rows)))
    previous.save(output/'pairs.csv',pairs)
    previous.save(output/'effects.csv',list(effects(pairs)))
    plots(blocks,output)
    print(len(rows),'physical attempts',dict(Counter(r['status'] for r in rows)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',default='tbfinal16')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report(REPO/'local-runs'/args.task,args.output)
