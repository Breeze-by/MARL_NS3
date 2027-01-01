"""Render the integrated report from closed cases on the host."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                     'axes.titleweight':'bold','axes.titlepad':14,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#cbd5e1','text.color':'#193247',
                     'axes.labelcolor':'#334155','xtick.color':'#334155','ytick.color':'#334155'})
navy,green,red,gray='#205994','#007d72','#c64327','#7d91a6'


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def plot(batch):
    by_id={r['id']:r for r in read(HERE/'results.csv')}
    slots=[m+str(k) for m in 'xzw' for k in (1,2,3)]
    rows=[by_id[batch+'-'+s] for s in slots]
    labels=[s.upper()+('' if r['qualified']=='True' else ' ×') for s,r in zip(slots,rows)]
    fig,axes=plt.subplots(2,2,figsize=(13.6,8.1))
    fig.subplots_adjust(left=.066,right=.975,top=.84,bottom=.105,hspace=.56,wspace=.21)
    fig.text(.055,.943,'ROSORIN   /   三车联合探索     '+batch.upper(),fontsize=20,weight='bold')
    fig.text(.055,.897,'X  交叉走廊     Z  折线挡墙     W  宽门房间      ·      每图 3 组物理与无线种子      ·      蓝柱为中央覆盖时间，绿点为实测停点',color='#475569')
    for ax in axes.flat:
        ax.grid(axis='y',color='#e2e8f0',lw=.8)
        ax.set_axisbelow(True)
    for ax in axes.flat[:3]:
        ax.set_xticks(range(len(labels)),labels)
        ax.set_xlim(-.55,len(labels)-.45)
        for x in (2.5,5.5):
            ax.axvline(x,color='#d3dce5',lw=1)
    ax=axes[0,0]
    ax.set_title('中央收到的地图首次达到 98% 覆盖',loc='left')
    ax.set_ylabel('仿真秒')
    for i,r in enumerate(rows):
        if r['T98_s']:
            v=float(r['T98_s'])
            ax.bar(i,v,.59,color=navy if r['qualified']=='True' else gray)
            ax.text(i,v+2,f'{v:.1f}',ha='center',fontsize=10)
        else:
            ax.text(i,3,'未达',ha='center',color=red,fontsize=9)
    ax.set_ylim(0,max(float(r['T98_s'] or 0) for r in rows)*1.22+3)
    ax=axes[0,1]
    ax.set_title('每个成功目标的首次停稳误差',loc='left')
    ax.set_ylabel('厘米')
    ax.axhline(10,color=red,ls='--',lw=1.3)
    for i,r in enumerate(rows):
        file=HERE/r['id']/'arrivals.csv'
        values=[100*float(g['error_m']) for g in read(file) if g['error_m']] if file.exists() else []
        offsets=np.linspace(-.23,.23,len(values)) if len(values)>1 else [0]
        for x,v in zip(offsets,values):
            ax.scatter(i+x,v,c=green if v<=10 else red,s=34,zorder=4)
    ax.set_ylim(bottom=0,top=max(12,ax.get_ylim()[1]))
    ax=axes[1,0]
    ax.set_title('Gazebo 仿真速度与墙钟时间之比',loc='left')
    ax.axhline(1,color=gray,ls='--')
    for i,r in enumerate(rows):
        if r['min_1s_rtf']:
            x,y=float(r['min_1s_rtf']),float(r['rtf'])
            ax.plot([i,i],[x,y],color='#b1c0cd',lw=2)
            ax.scatter(i,x,s=35,color=gray,label='最慢完整秒' if not i else None,zorder=3)
            ax.scatter(i,y,s=42,color=navy,label='任务平均' if not i else None,zorder=3)
    ax.set_ylim(0,1.07)
    ax.legend(frameon=False,loc='lower left',ncol=2)
    ax=axes[1,1]
    ax.set_title('未知通道挑战 B6   /   车身中心位置',loc='left')
    d=HERE/'challenge-b6'
    audit=json.loads((d/'challenge-audit.json').read_text())
    data=[((t-audit['start_ns'])/1e9,p[0][0],p[2][0]) for t,p in json.loads((d/'physical.json').read_text())
          if audit['start_ns']<=t<=audit['end_ns']]
    t,a,b=np.array(data).T
    ax.axhspan(-1.6,2.9,color='#eaf2f8',label='通道范围')
    ax.axvline(120,c=red,ls='--',lw=1)
    ax.plot(t,a,label='一号车',c=navy,lw=2)
    ax.plot(t,b,label='三号车',c=green,lw=2)
    ax.set(xlim=(0,t[-1]),ylim=(-4.1,5.6),xlabel='仿真秒（虚线为常规 120 秒截点）',ylabel='纵向位置 / 米')
    ax.legend(frameon=False,loc='lower center',ncol=3,fontsize=10)
    fig.text(.055,.023,'右下图为单独的 200 秒挑战，随后按车体轮廓复核出入口。其余三图仅统计 9 轮主试验，停稳点包括回撤。',fontsize=10,color='#475569')
    fig.savefig(HERE/(batch+'-results.png'),dpi=150)


if __name__=='__main__':
    import sys
    plot(sys.argv[1])
