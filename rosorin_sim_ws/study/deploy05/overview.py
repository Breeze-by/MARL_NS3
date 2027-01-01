"""Draw only measured data. Run on the host after validate_sil."""
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent
INK,BLUE,TEAL,RED,MUTED='#182f46','#2469aa','#02796b','#bf422e','#76899b'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'axes.unicode_minus':False,
                     'axes.titleweight':'bold','axes.titlepad':14,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#c6d3db','text.color':INK,
                     'axes.labelcolor':INK,'axes.titlecolor':INK,'xtick.color':INK,'ytick.color':INK})


def read(case,file):
    return json.loads((HERE/case/file).read_text())


def summary():
    rows={r['id']:r for r in csv.DictReader((HERE/'deployments.csv').open())}
    cases=[f'field-{m}{n}' for m in 'xzw' for n in range(1,4)]
    fig,ax=plt.subplots(2,2,figsize=(14.5,8.6))
    fig.subplots_adjust(top=.82,left=.075,right=.967,bottom=.115,wspace=.24,hspace=.57)
    fig.text(.06,.93,'ROSORIN   /   四域三车闭环与专项复测',fontsize=20,weight='bold')
    fig.text(.06,.885,'上排为 9 轮常规探索      X  交叉走廊      Z  折线挡墙      W  宽门房间          下排为单独的标定对照和短时断链试验',color='#465d70')
    for a in ax.flat:
        a.set_axisbelow(True)
        a.grid(axis='y',lw=.8,color='#e2ebee')
    for a in ax[0]:
        a.set_xticks(range(9),[k[-2:].upper() for k in cases])
        a.set_xlim(-.56,8.56)
        for x in (2.5,5.5):
            a.axvline(x,color='#d6dee5')
    a,b=ax[0]
    a.set_title('达到 98% 正确覆盖所用时间',loc='left')
    a.set_ylabel('仿真秒')
    b.set_title('已报告成功目标的首次实停误差',loc='left')
    b.axhline(10,color=RED,ls='--',lw=1.4)
    b.set_ylabel('厘米')
    for j,k in enumerate(cases):
        r=rows[k]
        ok=r['qualified']=='True' and r['sil_verified']=='True'
        if ok and r['T98_s']:
            t=float(r['T98_s'])
            a.bar(j,t,.61,color=BLUE)
            a.text(j,t+1.3,f'{t:.1f}',ha='center',fontsize=10)
        else:
            a.text(j,3,'停机' if not ok else '未达',ha='center',color=RED,fontsize=10)
            b.axvspan(j-.43,j+.43,color='#f9e8e5',zorder=-2)
        stop_points(b,k,j)
    a.set_ylim(0,a.get_ylim()[1]*1.16)
    b.set_ylim(0,max(12,b.get_ylim()[1]*1.05))
    c,d=ax[1]
    c.set_title('雷达安装偏角与真实停点',loc='left')
    c.set_ylabel('厘米')
    c.axhline(10,color=RED,ls='--',lw=1.4)
    cases=['angle-x1','cal-x1','same-rough-x1','cal-rough-x1']
    for j,k in enumerate(cases):
        stop_points(c,k,j)
    c.set_xlim(-.55,3.55)
    c.set_xticks(range(4),['仅偏角','偏角标定后','组合扰动','组合标定后'])
    c.set_ylim(bottom=0)
    c.axvline(1.5,color='#c6d3db')
    d.set_title('二号车无线中断 120 ms 后的恢复',loc='left')
    events=read('rf-brief','trial.json')['events']
    hold=next(e[4]/1e9 for e in events if e[1:3]==[2,'hold'])
    release=next(e[0]/1e9 for e in events if e[1:3]==[2,'released'])
    xy=[(t/1e9,p[1][3]) for t,p in read('rf-brief','physical.json') if 24.8e9<=t<=27.5e9]
    d.axvspan(25.5,25.62,color='#f3b0a4',label='无线衰减')
    d.axvspan(hold,release,color='#d5e5f2',label='暂停至授权解除')
    d.plot(*zip(*xy),lw=2.2,c=TEAL)
    d.set(xlim=(24.8,27.5),ylim=(0,.30),ylabel='实际平移速度（m/s）',xlabel='仿真启动后的秒数')
    d.legend(loc='upper center',frameon=False,ncol=2,fontsize=10)
    fig.text(.06,.03,'实停误差用原始目标和车身轮轴中心计算。虚线为 10 cm，红点为超差，淡红底为停机轮的诊断值。缺测不算通过。',color='#465d70',fontsize=10)
    fig.savefig(HERE/'overview.png',dpi=140)


def stop_points(ax,case,index):
    values=[100*float(r['error_m']) for r in csv.DictReader((HERE/case/'arrivals.csv').open())
            if r['error_m']]
    for x,v in zip(np.linspace(-.24,.24,len(values)) if len(values)>1 else [0],values):
        ax.scatter(index+x,v,c=RED if v>10 else TEAL,s=36,zorder=3)


if __name__=='__main__':
    summary()
