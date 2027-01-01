"""Pair the recorded B6 / early-yield runs. Host Python, after scoring."""
from pathlib import Path
import csv
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE=Path(__file__).resolve().parent
NAMES=['原场地 1','原场地 2','原场地 3','起点错位','远端起步','窄通道']
COLORS=['#62758c','#007a6f']
RED='#c24527'


def read(case):
    d=HERE/case
    r=json.loads((d/'result.json').read_text())
    order=r['order']
    arm={'base':'B6','varbase':'B6','early':'early','varearly':'early',
         'final':'observe','view':'observe','audit':'followup','settle':'confirm'}[case.split('-')[0]]
    row=dict(id=case,arm=arm,seed=order['seed'],wifi_seed=order['wifi_seed'])
    for name in ('qualified','reason','east_s','west_s','dual_clear_elapsed_s','validated_clear_120',
                 'return_sent_s','return_success_s','return_settled_s','return_confirmed_s','task_confirmed',
                 'goals','successes','within_10cm','max_error_m','cycles','missed','host_late'):
        row[name]=r.get(name)
    if r['return_attempts']:
        row['return_sent_s']=r['return_attempts'][-1]['sent_s']
    row['complete_120']=bool(r['confirmed_clear_120'] and r['return_settled_120']
        and r['return_confirmed_s']<=120 and r['all_successes_10cm'])
    for key in ('min_gap_m','min_wall_gap_m','mutual_waits','waits','confirmed_cancels'):
        row[key]=r['traffic'].get(key)
    row['frames']=r['radio'].get('native')
    row['rtf']=r['pace'].get('actual_rtf')
    row['early_detection_s']=None
    if (d/'trial.json').exists():
        events=json.loads((d/'trial.json').read_text())['events']
        row['early_detection_s']=next(((e[0]-r['start_ns'])/1e9 for e in events if e[2]=='opposing_plans'),None)
    return row


def main():
    rows=[]
    full=[]
    for n in range(1,7):
        prefix='var' if n>3 else ''
        latest='view' if n>3 else 'final'
        group=[read(f'{method}-{n}') for method in (prefix+'base',prefix+'early',latest)]
        if any(len({r[k] for r in group})!=1 for k in ('seed','wifi_seed')):
            raise ValueError('Unmatched trial seeds')
        rows.extend((group[0],group[-1]))
        full.extend(group)
    full.extend(read(name) for name in ('audit-4','audit-6','settle-4','settle-6'))
    with (HERE/'results.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(full)

    plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                         'text.color':'#1a3248','axes.labelcolor':'#1a3248','xtick.color':'#425466',
                         'ytick.color':'#425466','axes.spines.top':False,'axes.spines.right':False,
                         'axes.edgecolor':'#d2dce4'})
    fig,(a,b)=plt.subplots(1,2,figsize=(13.4,5.6),gridspec_kw={'width_ratios':[1.2,1]})
    fig.subplots_adjust(left=.09,right=.97,bottom=.19,top=.76,wspace=.27)
    fig.text(.047,.913,'ROSORIN   /   提前让行与原会车策略',fontsize=19,weight='bold')
    a.set_title('双向清空（圆点）与最终停稳（方块）',loc='left',pad=14,weight='bold')
    a.axvline(120,color=RED,ls='--',lw=1.3)
    a.set_yticks(range(6),NAMES)
    a.set_ylim(5.55,-.65)
    lo=75
    hi=152
    for n,row in enumerate(rows):
        j=n%2
        y=n//2+(.16 if j else -.16)
        first=row['dual_clear_elapsed_s']
        last=row['return_settled_s']
        if row['qualified'] and first is not None:
            a.plot(first,y,'o',color=COLORS[j],ms=6)
            lo=min(lo,first-3)
            if last is not None:
                a.plot([first,last],[y,y],color=COLORS[j],lw=2)
                a.plot(last,y,'s',color=COLORS[j],ms=6)
                a.text(last+1.6,y,f'{last:.1f}',va='center',color=COLORS[j],fontsize=10)
                hi=max(hi,last+13)
            else:
                a.text(first+2,y,'未停稳',color=RED,va='center')
        else:
            a.text(79,y,'未完成双向清空' if row['qualified'] else ('心跳超时' if row['reason']=='fault_heartbeat' else '记录不合格'),color=RED,va='center')
    a.set_xlim(lo,hi)
    a.axhline(2.5,ls=':',lw=1,color='#aabcca')
    a.grid(axis='x',lw=.7,color='#e2e8f0')
    a.set_xlabel('任务开始后仿真秒数')
    b.set_title('原场地第 1 组  /  让行车的实际位置',loc='left',pad=14,weight='bold')
    b.axhspan(-1.6,2.9,color='#ecf3f9')
    b.text(6,.3,'通道内',color='#687e91')
    b.axvline(120,color=RED,ls='--',lw=1.3)
    for row,color in zip(rows[:2],COLORS):
        d=HERE/row['id']
        r=json.loads((d/'result.json').read_text())
        track=[((t-r['start_ns'])/1e9,p[2][0]) for t,p in json.loads((d/'physical.json').read_text())
               if r['start_ns']<=t<=r['end_ns']]
        b.plot(*zip(*track),lw=2.5,c=color)
    b.set(xlim=(0,138),xlabel='任务开始后仿真秒数',ylabel='三号车纵向位置（米）')
    b.grid(axis='y',color='#d9e3ea')
    fig.legend(handles=[Line2D([],[],color=c,lw=2.5,label=s) for c,s in zip(COLORS,['B6 原策略','提前让行与补充观察'])]+
               [Line2D([],[],color=RED,ls='--',label='120 秒截点')],ncol=3,frameon=False,
               loc='upper right',bbox_to_anchor=(.98,.975))
    fig.text(.047,.045,'每组固定起点、物理和无线种子。清空按车身四角越过出口判定，右图曲线只表示车身中心。',color='#476076')
    fig.savefig(HERE/'comparison.png',dpi=150)


if __name__=='__main__':
    main()
