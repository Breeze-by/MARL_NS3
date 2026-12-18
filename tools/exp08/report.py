"""Publish an EXP-08 stage report in a fresh directory after all writers have exited."""
import argparse
import csv
import json
from pathlib import Path
import os

from .analysis import ARMS, LABEL, MAPS, arm_summary, collect, effects, grouped, interactions, pair_records
from .batch import REPO, task_path


STAGES = dict(pilot='探索先导',formal='正式配对',pressure='独立压力先导')


def save_csv(path,rows,header):
    columns = list(dict.fromkeys([*header,*(key for row in rows for key in row)]))
    with path.open('x',encoding='utf-8',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader()
        for r in rows:
            writer.writerow({key: json.dumps(v,ensure_ascii=False,allow_nan=False) if isinstance(v,(list,dict))
                             else round(v,9) if isinstance(v,float) else v for key,v in r.items()})


def plots(rows,scope,output):
    import matplotlib
    matplotlib.use('Agg')
    import numpy as np
    from matplotlib import pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11})
    table=grouped(rows)
    blocks=sorted(table,key=lambda key:(list(MAPS).index(key[0]),key))
    arms=[arm for arm in 'DEFABC' if any(arm in g for g in table.values())]
    cmap=LinearSegmentedColormap.from_list('teal',['#c1eee4','#eaf7f2','#fff3d4'])
    fig, axes=plt.subplots(1,2,figsize=(14,3.0+.43*len(blocks)))
    fig.subplots_adjust(left=.108,right=.98,wspace=.23,bottom=.95/fig.get_size_inches()[1],
                        top=1-1.12/fig.get_size_inches()[1])
    fig.text(.027,1-.35/fig.get_size_inches()[1],f'三车探索 · {scope}  |  从 G20 到首次有效覆盖',weight='bold',fontsize=17,color='#152940')
    for ax,(metric,title) in zip(axes,[('T95_s','T95  记录进度'),('T98_s','T98  结束探索')]):
        ax.set_xlim(0,len(arms)); ax.set_ylim(len(blocks),0)
        ax.set_yticks(np.arange(len(blocks))+.5,[MAPS[b[0]]+' '+b[1:] for b in blocks])
        ax.set_xticks(np.arange(len(arms))+.5,[LABEL[a][2:] for a in arms])
        ax.tick_params(length=0); ax.xaxis.tick_top()
        ax.set_title(title,loc='left',pad=12,fontsize=13,weight='bold')
        for spine in ax.spines.values():
            spine.set_visible(False)
        for i,block in enumerate(blocks):
            for j,arm in enumerate(arms):
                row = table[block].get(arm)
                value, color = '—','#f4f6f9'
                if row and row['eligible']:
                    amount = row[metric]
                    value = '未达' if amount is None else f'{amount:.2f}'
                    color = '#f7c4ad' if amount is None else cmap(min(1,max(0,amount/120)))
                    if not row['strict']:
                        value += '*'
                elif row:
                    value = '未跑' if row['status']=='UNRUN' else '缺测'
                    color = '#e2e6ec'
                ax.add_patch(Rectangle((j,i),1,1,facecolor=color,edgecolor='white'))
                ax.text(j+.5,i+.5,value,ha='center',va='center',fontsize=10,color='#102c3e')
            if i and block[0]!=blocks[i-1][0]:
                ax.axhline(i,color='#a4b0bb',lw=.8)
        if len(arms)==6:
            ax.axvline(3,color='#506779',lw=1.)
    fig.text(.027,.48/fig.get_size_inches()[1],'同一行使用相同地图、起点和物理种子。数字为仿真秒，颜色由绿到黄表示用时增加。未达表示有合格数据且跑满预算。',fontsize=10)
    fig.text(.027,.20/fig.get_size_inches()[1],'* 表示接触监测缺口。缺测包含启动、运行或审计未通过。— 表示本阶段未安排。F1 固定。',fontsize=10)
    fig.savefig(output/'coverage.png',dpi=155)
    plt.close(fig)
    candidates=[a for a in arms if a not in ('A','D')]
    if not candidates:
        return
    fig,ax=plt.subplots(figsize=(10,4.8))
    fig.subplots_adjust(top=.79,bottom=.23,left=.14,right=.93)
    fig.text(.04,.9,'预约是否改变派发，是否真正完成了交接',fontsize=16,weight='bold',color='#152940')
    x=np.arange(len(candidates))
    groups=[[r for r in rows if r['arm']==a and r['strict']] for a in candidates]
    chart=(('solves','运行求解器','#54759a'),('changed_dispatches','真实任务排队','#e1a34c'),
           ('strict_handoffs','核实双车交接','#168978'))
    for j,(key,label,color) in enumerate(chart):
        vals=[sum(bool(r[key]) for r in group) for group in groups]
        bc=ax.barh(x+(j-1)*.23,vals,.22,label=label,color=color)
        ax.bar_label(bc,padding=4,fontsize=10)
    ax.set_xlim(0,max(1,max(map(len,groups)))+.8)
    ax.set_yticks(x,[f'{LABEL[a][2:]}  ({len(group)})' for a,group in zip(candidates,groups)])
    ax.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0)
    ax.invert_yaxis()
    ax.legend(frameon=False,ncol=3,loc='lower left',bbox_to_anchor=(0,-.31))
    fig.text(.04,.035,'单位为窗口数。只取两路接触监测均合格的窗口，括号内为分母。每项每窗最多计一次。',fontsize=10)
    fig.savefig(output/'handoffs.png',dpi=155)
    plt.close(fig)


def summary(output,task,plan,attempts,rows,arms,contrasts,draw):
    def link(path):
        return os.path.relpath(REPO/path,output)
    stage = STAGES[plan['stage']]
    completed = sum(r['eligible'] for r in rows)
    sequence = sorted({r['arm'] for r in rows})
    resumed = sum(r['superseded'] for r in attempts)
    text=[f'# EXP-08 {stage} · {task.name}', '',
          f'按[封存计划]({link(task/"plan.json")})共 {len(rows)} 个位置，实际准入 {len(attempts)} 次，'
          f'其中 {resumed} 次留下独立后继。{completed} 个位置可评价，'
          f'{sum(r["strict"] for r in rows)} 个位置同时具备完整 ROS 和 Gazebo 原生接触监测。', '',
          f'[研究协议]({link("docs/EXP08_COORDINATION_STUDY.md")}) · [逐次尝试](attempts.csv) · '
          '[计划位置](slots.csv) · [分图汇总](arms.csv) · [原始日志]('+link(task)+')','']
    if plan['stage']!='formal':
        text+=['本阶段单独验收，不并入正式配对。','']
    if completed<len(rows):
        text+=['未运行、启动前失败、保护中断或证据不足的身份和原始退出状态保留在表中。','']
    text+=['## 覆盖结果','',
           '| 配置 | 可评价 / 计划 | 其中达 T95 | 其中达 T98 | 双源合格子集达 T98 | 进展取消次数 |',
           '| --- | ---: | ---: | ---: | ---: | ---: |']
    for r in arms:
        if r['scope']=='all':
            text.append(f"| {r['configuration']} | {r['eligible']}/{r['scheduled']} | {r['T95_hits']} | "
                        f"{r['T98_hits']} | {r['T98_strict_hits']}/{r['strict']} | {r['progress_cancellations']} |")
    text+=['','仅按中央实收且质量合格的融合地图，自 G20 计时。T95 只记录，T98 触发收尾。'
           '至 G140 未达保留未达状态，不代填用时。窗口长短不同，累计等待和取消次数也受观察时长影响。','']
    if draw:
        text+=['![六臂逐窗口覆盖时间](coverage.png)','']
    text+=['## 同图同种子对照','',
           '按同一分配器下 C0、C1、C2 三方都有合格观察的区组比较 T98。差值为前者减后者。'
           '同时达标才比较时间，表中时间单位是仿真秒。','',
           '| 对照 | 共同区组 | 仅前者达 | 仅后者达 | 均未达 | 均达 | 配对用时差中位数 | 快 / 平 / 慢 |',
           '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |']
    for e in contrasts:
        if (e['scope'],e['sample'],e['level'])!=('all','common3','T98'):
            continue
        delta='—' if e['median_delta_s'] is None else f"{e['median_delta_s']:+.2f}"
        text.append(f"| {e['contrast']} | {e['n']} | {e['first_only']} | {e['second_only']} | "
                    f"{e['neither']} | {e['both']} | {delta} | {e['faster']}/{e['tied']}/{e['slower']} |")
    text+=['','[逐对结果](pairs.csv) · [T95 与 T98、两两、三方、六臂及逐图剔除结果](effects.csv) · '
           '[六臂共同区组的差异](interactions.csv) · [A 与 C 的交互汇总](interaction-summary.csv)','',
           '## 从冲突到交还','',
           '同一次请求以机器人、任务令牌和动作 UUID 关联。对已选中但排队的任务，保留原选点时刻和实际提交时刻。'
           '下表分母仅取双源合格窗口，计数为至少一次相应事件的窗口数。','',
           '| 配置 | 双源完整 | 有求解 | 实际排队 | 严格核实交接 |',
           '| --- | ---: | ---: | ---: | ---: |']
    for r in arms:
        if r['scope']=='all' and r['arm'] in 'BCEF':
            text.append(f"| {r['configuration']} | {r['strict']} | {r['solves_strict_windows']} | "
                        f"{r['changed_dispatches_strict_windows']} | {r['strict_handoffs_strict_windows']} |")
    text+=['','C0 没有资源租约，不计算预约次数。真实交接需要前后两车按方向穿越、'
            '完整动作和车端许可记录、前车清空后交还、后车区外等待并在授权后实穿。'
            '到达 T98 时未结束的通行段保留截断状态。','']
    if draw and set(sequence).intersection('BCEF'):
        text+=['![双源完整窗口的协调证据](handoffs.png)','']
    text+=['[实际动作](requests.csv) · [拦截](blocked.csv) · [路线相遇](interference.csv) · '
           '[求解](solves.csv) · [等待](waits.csv) · [依赖](dependencies.csv) · '
           '[占区与清空](visits.csv) · [交接](handoffs.csv)','',
           '## 缺口与适用范围','']
    noteworthy=[r for r in attempts if not r['strict'] or r['T98_s'] is None]
    if noteworthy:
        text+=['| 尝试 | 配置 | 状态 | 证据 |','| --- | --- | --- | --- |']
        for r in noteworthy:
            outcome=('接触监测有缺口' if r['eligible'] and not r['strict'] else
                     '未达 T98' if r['eligible'] else r['status'])
            path=next(p for p in (r.get('audit'),r.get('proof'),r.get('result'),task/'execution.jsonl')
                      if p and (REPO/p).exists())
            text.append(f"| {r['identity']} | {r['configuration']} | {outcome} | [原记录]({link(path)}) |")
        text.append('')
    text+=['每轮三车共用一组起点和物理种子，逐车事件不能视为独立重复。'
           '本机曾发生权限失陷，当前结果限本地仿真。不能凭未见碰撞、单图提速或无竞争窗口认定通用安全与最优。','']
    with (output/'README.md').open('x') as f:
        f.write('\n'.join(text))


def publish(task,output,draw=True):
    plan,attempts,rows,details = collect(task)
    arms=arm_summary(rows)
    pairs=pair_records(rows)
    contrasts=effects(pairs)
    cross,averages=interactions(rows)
    output.mkdir(parents=True,exist_ok=False)
    for filename,items in [('attempts',attempts),('slots',rows),('arms',arms),('pairs',pairs),
                           ('effects',contrasts),('interactions',cross),('interaction-summary',averages)]:
        header = ['block','contrast','level'] if filename=='interactions' else []
        save_csv(output/(filename+'.csv'),items,header)
    for name,entries in details.items():
        save_csv(output/(name+'.csv'),entries,['identity','configuration','block','eligible','strict_window','audit'])
    if draw:
        plots(rows,STAGES[plan['stage']],output)
    summary(output,task,plan,attempts,rows,arms,contrasts,draw)
    print(task.name,len(attempts),'attempts',sum(r['eligible'] for r in rows),'eligible',output)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--tables-only',action='store_true')
    args=parser.parse_args()
    publish(task_path(args.task),args.output.resolve(),draw=not args.tables_only)
