"""Compare actual 30 s windows, including a short final block for early stops."""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import fontManager
import numpy as np

fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False,
                     'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.grid':True,'grid.color':'#dfeaf0','axes.axisbelow':True})
fig,axes=plt.subplots(2,1,figsize=(10.5,6.1),layout='constrained')
fig.suptitle('单车长时建图  ·  每 30 个仿真秒的峰值',fontsize=15,color='#10334f')
for name,label,color in zip(sys.argv[1:],['06a  锁外构图','06b  匹配与校正优化','06c  核函数优化'],
                            ['#936420','#74599b','#006d77']):
    p=Path(name)
    trace=list(csv.DictReader((p/'trace.csv').open()))
    maps=list(csv.DictReader((p/'projection.csv').open()))
    t0=int(trace[0]['sim_ns'])
    elapsed=np.array([float(r['elapsed_s']) for r in trace])
    tf=np.array([(int(r['sim_ns'])-int(r['tf_ns']))/1e6 for r in trace])
    stamp=np.array([(int(r['observation'])-t0)/1e9 for r in maps])
    work=np.array([int(r['scan_work_us'])/1e3 for r in maps])
    end=min(elapsed[-1],1800.)
    for ax,t,values in zip(axes,[elapsed,stamp],[tf,work]):
        edges=np.arange(0,end,30.)
        points=[(min(i+30.,end)/60,values[(t>=i)&(t<min(i+30.,end+.0001))])
                for i in edges]
        points=[(x,y.max()) for x,y in points if len(y)]
        x,y=zip(*points)
        ax.plot(x,y,label=label,color=color,lw=1.75)
        ax.scatter(x[-1],y[-1],s=26,color=color)
axes[0].axhline(300,color='#bf4b35',linestyle='--',label='门控时限 300 ms',lw=1.25)
axes[0].legend(loc='upper left',bbox_to_anchor=(0,1.18),ncol=4,frameon=False)
axes[0].set_ylabel('地图变换年龄（ms）')
axes[1].set_ylabel('扫描处理耗时（ms）')
axes[1].set_xlabel('试验时间（仿真分钟）')
for ax in axes:
    ax.set_xlim(0,30.4)
    ax.set_ylim(bottom=0)
fig.savefig('timing.png',dpi=150)
