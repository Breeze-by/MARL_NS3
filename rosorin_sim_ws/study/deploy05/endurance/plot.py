"""Visualize logged positions and timing only, after the experiment has closed."""
import csv,json,sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import fontManager
from matplotlib.patches import Rectangle
from matplotlib.collections import LineCollection
import numpy as np
from xml.etree import ElementTree as ET

out=Path(sys.argv[1])
summary=json.loads((out/'summary.json').read_text())
fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False,
                     'font.size':10,'axes.titlesize':12,'axes.titlepad':12,'axes.labelcolor':'#2b4255',
                     'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
                     'grid.color':'#dfeaf0','axes.axisbelow':True,'axes.edgecolor':'#94acbb'})
d=list(csv.DictReader((out/'trace.csv').open()))
get=lambda k:np.array([float(s[k]) for s in d])
t=get('elapsed_s')/60
x,y=get('x'),get('y')
f,axes=plt.subplots(2,2,figsize=(12.,7.8),layout='constrained')
f.suptitle('ROSORIN 单车闭环耐久观测   ·   '+f'{t[-1]:.2f} 仿真分钟',fontsize=16,color='#10334f')
ax=axes[0,0]
ax.set_title('车体实测轨迹和场内障碍物')
for m in ET.parse(out/'scene.world').findall('world/model'):
    if m.get('name') in ('floor','tb1'):continue
    px,py=map(float,m.findtext('pose').split()[:2])
    w,h=map(float,m.findtext('link/collision/geometry/box/size').split()[:2])
    ax.add_patch(Rectangle((px-w/2,py-h/2),w,h,color='#465c70'))
xy=np.stack([x,y],axis=1)
ax.add_collection(LineCollection(np.stack([xy[:-1],xy[1:]],axis=1),colors='#067483',linewidths=.7,alpha=.65))
targets=json.loads((out/'events.jsonl').read_text().splitlines()[0])['targets']
for k,(px,py,_) in enumerate(targets,1):
    ax.scatter(px,py,marker='o',s=28,c='#be572c',zorder=3)
    ax.text(px+.08,py+.08,str(k),color='#8f4322',size=9)
ax.set(xlim=(-3,3),ylim=(-2.4,2.4),aspect='equal',xlabel='x (m)',ylabel='y (m)')
ax=axes[0,1]
ax.set_title('定位误差   ·   每 15 仿真秒的第 95 百分位')
bucket=(t*4).astype(int)
for key,name,color in [('raw','关节轮速积分','#7e5793'),('ekf','EKF 里程计','#bb5525'),('slam','SLAM 修正','#007679')]:
    err=np.hypot(get(key+'_x')-x,get(key+'_y')-y)
    v=[np.percentile(err[bucket==j],95) for j in np.unique(bucket)]
    ax.semilogy(np.unique(bucket)/4+.125,v,label=name,color=color,linewidth=1.4)
ax.legend(frameon=False,loc='upper left',ncol=3,fontsize=8)
ax.set(xlabel='仿真时间 (min)',ylabel='平面距离 (m，对数轴)')
ax=axes[1,0]
ax.set_title('导航成功且停稳的目标误差')
a=[e for e in csv.DictReader((out/'summary-arrivals.csv').open()) if e['status']=='4' and e['settled']=='True']
ax.scatter([float(e['t_s'])/60 for e in a],[100*float(e['truth_error_m']) for e in a],s=18,color='#056d83')
ax.axhline(10,color='#bc522e',ls='--',label='10 cm 位置容差')
ax.legend(frameon=False,loc='upper left')
ax.set(xlabel='仿真时间 (min)',ylabel='车体至目标 (cm)',ylim=(0,max(12,110*summary['maximum_arrival_m'])))
ax=axes[1,1]
ax.set_title('建图进程驻留内存   ·   每 5 仿真秒采样')
ax.plot(t,get('slam_rss_kib')/1024,color='#014e83',linewidth=1.5)
ax.set(xlabel='仿真时间 (min)',ylabel='RSS (MiB)')
for ax in [axes[0,1],*axes[1,:]]:
    ax.set_xlim(0,t[-1]+.1)
    ax.axvline(10,ls=':',color='#808f9d',lw=1.)
f.savefig(out/'endurance.png',dpi=145)
