"""Draw the paired per-case results, without pooling supplemental runs."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

root=Path(__file__).resolve().parent
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False})
jobs=[prefix+m+str(k) for prefix,seeds in [('',[1,2,3]),('mild-',[2]),('combo-',[3])]
      for m in 'xzw' for k in seeds]
indicators=['工程及 T98','自主结束','结束证据达标','全程地图','控制守时','停点全达标','严格通过']


def matrix(batch):
    path=root.parent/'deploy05/deployments.csv' if batch=='field' else root/(batch+'-results.csv')
    with path.open() as f:
        rows={r['id']:r for r in csv.DictReader(f)}
    def grades(r):
        return [r['qualified']=='True' and bool(r['T98_s']),r['reason']=='frontiers_exhausted',
                r['finish_supported']=='True',r['full_quality']=='True',r['control_timely']=='True',
                int(r['successes'] or 0)>0 and r['successes']==r['within_10cm'],
                r.get('strict06',r['strict_deployment'])=='True']
    return [grades(rows[batch+'-'+job]) for job in jobs]


fig,ax=plt.subplots(figsize=(10.6,16.5),facecolor='white')
ax.set(xlim=(-3,17),ylim=(0,45.4))
ax.axis('off')
def text(x,y,s,size=10,color='#193653',bold=False,align='center'):
    ax.text(x,y,s,ha=align,va='center',fontsize=size,color=color,weight='bold' if bold else 'normal')
text(-2.7,44.85,'三车闭环  /  逐工单验收',18,bold=True,align='left')
text(-2.7,43.95,'每个方格代表一轮。绿色通过，浅灰未过或证据不足。右侧为通过轮数。',11,align='left')
for x,label in [(4.5,'常规'),(10.65,'轻扰动'),(13.8,'组合扰动'),(16.2,'合计')]:
    text(x,42.9,label,11,bold=True)
for j,n in enumerate(jobs):
    text(j+.5+.15*((j>=9)+(j>=12)),42.05,n[-2:].upper())
for i,(batch,title) in enumerate([('field','原四域配置'),('joint','时钟同步、地图快照与在途复核'),('refresh','更新地图复核、停点间距与控制器分核'),('release','扫描匹配加速、共享核心与提前复观'),('shared','合图转向净空检查 · 完整闭环复测')]):
    data=matrix(batch)
    top=41.1-8.2*i
    text(-2.7,top,title,12,bold=True,align='left')
    for k,tag in enumerate(indicators):
        y=top-k-.95
        text(-.23,y,tag,10,bold=k==6,align='right')
        for j,row in enumerate(data):
            x=j+.15*((j>=9)+(j>=12))
            ax.add_patch(Rectangle((x+.04,y-.41),.92,.82,color=('#006956' if k==6 else '#22a58a') if row[k] else '#e6ebef',lw=0))
        text(16.2,y,str(sum(r[k] for r in data))+'/15',10,bold=True)
text(-2.7,.48,'X 交叉走廊    Z 折线挡墙    W 宽门房间    数字为种子编号    每轮预算 120 仿真秒',10,align='left')
fig.tight_layout(pad=.6)
fig.savefig(root/'overview.png',dpi=160)
