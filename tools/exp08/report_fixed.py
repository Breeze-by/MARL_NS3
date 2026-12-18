"""Render the original EXP-08 fixed pilots from closed audits only."""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT/'local-runs/tb8fix18'
OUTPUT = ROOT/'results/exploration-exp08/fixed-timeline.png'
CASES = {'S01':('i1n','i1a','i1b'),'S02':('n1n','n1a','n1b')}
INK = '#163248'
MUTED = '#425c6f'
ALERT = '#a72d25'
PALETTE = {'tb1':'#116ba4', 'tb2':'#ad5a0f'}
SHADE = '#ffd4cc'


def closed_audits():
    """Only read the six completed S01/S02 cases, independent of any later run."""
    result = {}
    for scenario,names in CASES.items():
        group=[]
        for name,variant in zip(names,('NR','C1','C2'),strict=True):
            row = json.loads((SOURCE/f'audit/{name}.json').read_text())
            proof = json.loads((SOURCE/f'post-exit/{name}/proof.json').read_text())
            if (row['identity']!=name or row['scenario']!=scenario or row['variant']!=variant
                    or not row['full_window'] or not proof['all_owners_writers_gone']
                    or not proof['owned_requests_closed'] or not proof['copy_complete']
                    or proof['actual_window']!={'start':20.,'end':140.,'duration':120.}):
                raise ValueError(f'Incomplete exit evidence for {name}')
            group.append(row)
        if len({r['physics_seed'] for r in group})!=1:
            raise ValueError('Unmatched physics seeds')
        result[scenario]=group
    return result


def g(t):
    return 'G'+f'{t:.2f}'.rstrip('0').rstrip('.')


def note(scenario,row,robot):
    visit = [v for v in row['visits'] if v['robot']==robot][-1]
    goals = {r['goal_id']:r for r in row['goals']}
    entry = g(visit['first_request_g'])
    if scenario=='S01':
        if visit['grant_g'] is None:
            return f"{entry} 派发，{g(visit['end_goal_terminal_g'])} 成功"
        return f"{g(visit['grant_g'])} 放行，{g(visit['handback_g'])} 交还"
    if robot=='tb1':
        if row['variant']=='NR':
            return f"目标 6 在 {g(goals['6']['terminal_g'])} 中止，仍占道"
        if row['clearance_successes']:
            return f"{g(goals['10']['request_g'])} 追加清空，{g(visit['handback_g'])} 交还"
        return f"{g(visit['confirmed_clear_g'])} 离区，{g(visit['handback_g'])} 交还"
    last=goals['9']
    if last['outcome']!='canceled':
        raise ValueError('Expected original canceled ninth goal')
    if last['raw_terminal_g'] is not None:
        return f"{entry} 放行，{g(last['raw_terminal_g'])} 进展取消，仍占道"
    if visit['confirmed_clear_g'] is not None:
        return f"{entry} 放行，{g(visit['confirmed_clear_g'])} 离区，未交还"
    return f"{entry} 派发，{g(last['terminal_g'])} 收尾取消，仍占道"


def draw(data,path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'font.size':11,
                         'text.color':INK, 'axes.labelcolor':INK, 'xtick.color':MUTED,'ytick.color':INK})
    fig,axes=plt.subplots(2,1,figsize=(16,10.2))
    fig.subplots_adjust(left=.122,right=.72,top=.798,bottom=.112,hspace=.49)
    fig.text(.039,.944,'路口实现了轮流通过，窄道西返仍未交还',color=INK,weight='bold',fontsize=20)
    fig.text(.039,.902,'EXP-08  固定任务  ·  6 个独立窗口  ·  横轴为仿真时刻 G，观察范围 G20–140。'
             '两图分别放大不同时间段，按刻度读取。',color=MUTED,fontsize=11.5)
    legend = [Line2D([],[],color=color,lw=7,label=name+' 车身占区') for name,color in PALETTE.items()]
    legend += [Patch(facecolor=SHADE,label='两车共占区'),
               Line2D([],[],color=INK,marker='>',lw=1.2,label='放行与持权'),
               Line2D([],[],color=INK,marker='s',markersize=6,lw=0,label='交还'),
               Line2D([],[],color=ALERT,ls='--',lw=2,label='持权至截止'),
               Line2D([],[],color=ALERT,marker='x',mew=2,ms=8,lw=0,label='目标 9 取消')]
    fig.legend(handles=legend,ncol=len(legend),loc='center left',bbox_to_anchor=(.036,.857),
               frameon=False,fontsize=10.5,columnspacing=1.45,handlelength=1.75)
    for ax,(scenario,group) in zip(axes,data.items(),strict=True):
        first=scenario=='S01'
        start,stop,ticks=(50,86,range(50,86,5)) if first else (20,140,range(20,141,10))
        title='S01   十字路口' if first else 'S02   侧袋窄道'
        nr=group[0]
        title += f"    无预约共占 {nr['overlap_s']:.2f} 秒，C1、C2 均为零"
        ax.set_title(title,loc='left',fontsize=13.7,weight='bold',color=INK,pad=14)
        ax.text(1.035,1.075,'放行与动作结果' if first else '东穿与西返结果',
                transform=ax.transAxes,fontsize=12.5,weight='bold',va='center')
        ax.set_xlim(start,stop)
        ax.set_ylim(5.52,-.58)
        ax.set_xticks(ticks,[g(t) for t in ticks])
        ax.tick_params(length=0,pad=7)
        ax.spines[:].set_visible(False)
        ax.grid(axis='x',color='#dbe4e8',linewidth=.7,zorder=-3)
        ax.set_axisbelow(True)
        labels=[]
        for index,row in enumerate(group):
            y0=index*2
            if index%2==0:
                ax.axhspan(y0-.5,y0+1.5,color='#f2f6f9',zorder=-5)
            if index:
                ax.axhline(y0-.5,color='#c2d1db',lw=.85,zorder=-2)
            resource = row['resource']
            for pair in resource['simultaneous_base_in_region'].values():
                for left,right in pair['intervals_g']:
                    ax.fill_between([left,right],y0-.47,y0+1.47,color=SHADE,zorder=-1)
            mode = 'NR 无预约' if row['variant']=='NR' else row['variant']
            if not row['native_qualified']:
                mode += ' *'
            for j,robot in enumerate(PALETTE):
                y=y0+j
                labels.append(f'{mode}   {robot}')
                for lo,hi in resource['base_in_region'][robot]['intervals_g']:
                    ax.plot([lo,hi],[y,y],color=PALETTE[robot],lw=9,solid_capstyle='butt',zorder=2)
                for v in row['visits']:
                    if v['robot']!=robot or v['grant_g'] is None:
                        continue
                    released = v['handback_g'] is not None
                    edge = v['handback_g'] if released else stop
                    track=y-.24
                    ax.plot([v['grant_g'],edge],[track]*2,color=INK if released else ALERT,
                            ls='-' if released else '--',lw=1.65,zorder=4)
                    ax.plot(v['grant_g'],track,'>',color=INK,ms=6,zorder=5)
                    if released:
                        ax.plot(edge,track,'s',color=INK,ms=5,zorder=5)
                highlight = not first and robot=='tb2'
                ax.text(1.035,y,note(scenario,row,robot),transform=ax.get_yaxis_transform(),
                        ha='left',va='center',color=ALERT if highlight else INK,
                        fontsize=10.8,weight='bold' if highlight else 'normal')
                if highlight:
                    goal, = [q for q in row['goals'] if q['goal_id']=='9']
                    end=goal['terminal_g']
                    ax.plot(end,y,'x',color='white',ms=11,mew=4,zorder=6,clip_on=False)
                    ax.plot(end,y,'x',color=ALERT,ms=10,mew=2.5,zorder=7,clip_on=False)
        ax.set_yticks(range(6),labels)
        if not first:
            ax.axvline(140,color=ALERT,ls=':',lw=1.3,zorder=3,clip_on=False)
    fig.text(.039,.045,'目标 9 在 C1 由进展保护取消。NR 和 C2 的 G140 标记是停机取消回执，'
             '两者均缺完整原始动作终态。C2 已离区，通行权仍保留。',fontsize=10.6)
    fig.text(.039,.015,'*  窄道 C1 的原生接触监听仅到 G26.334。车身占区由独立模型观测计算，共占区不代表发生碰撞。'
             '每个场景只有一个配对种子。',fontsize=10.4,color=MUTED)
    with path.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=160,facecolor='white')
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=OUTPUT)
    args=parser.parse_args()
    draw(closed_audits(),args.output)
