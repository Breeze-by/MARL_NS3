"""Draw the registered matrix from summary.csv and the matched historical blocks."""
import csv

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle

from .budget import OUT


MAPS = dict(x='交叉走廊',z='折线挡墙',p='侧龛柱廊')
INK, SUB = '#163449','#4a6173'
STYLES = {
    'ok': ('合格且守时','#bce9d8','#005944'),
    'late': ('合格但超期','#ffe29d','#754707'),
    'clock': ('时钟或入口超时','#f7d0cc','#942c29'),
    'goal': ('目标超时','#ffdfbf','#944316'),
    'other': ('其他故障','#ded9f3','#4a3e7b'),
    'missing': ('缺闭合凭证','#ccd4de','#26394e'),
    'empty': ('未测','#f4f6f8','#9daeb9')}


def cell(run,reference):
    if run is None:
        return 'empty','—',''
    status = run['rate_status']
    clock = {'fixed_attempt_entry_ACK_wall_timeout':'入口超时',
             'actual_clock_progress_wall_timeout':'时钟停滞'}.get(run['clock_fault'],'')
    if run['evidence']=='outer_only':
        return 'missing','缺闭合凭证',clock
    if run['qualified']=='True':
        kind = {'within_budget':'ok','qualified_overrun':'late'}[status]
        if not run['T98_s']:
            return kind,'未达',''
        t = float(run['T98_s'])
        return kind,f'{t:.2f}',f"{t-float(reference['T98_s']):+.2f}"
    expired = int(run['ttl_refused'] or 0)>0
    if status=='late_goal_acceptance':
        return 'goal','接纳超时',clock
    if clock:
        return 'clock',clock,'目标过期' if expired else ''
    if expired:
        return 'goal','目标过期','节拍违规' if run['pacing_pass']=='False' else ''
    return 'other',{'exit_failure':'退出异常','startup_failure':'启动异常',
                    'pacing_failure':'节拍违规','port_refusal':'端口拒收'}.get(status,'工程异常'),''


def main():
    with (OUT/'historical-blocks.csv').open() as stream:
        history = {r['block']:r for r in csv.DictReader(stream)}
    matrix = {}
    with (OUT/'summary.csv').open() as stream:
        for run in csv.DictReader(stream):
            key = run['block'],int(run['period_ms'])
            base = history[run['block']]
            if key in matrix or base['task']!=run['reference_task'] or any(
                    base[k]!=run[k] for k in ('case','physics_seed','wifi_seed')):
                raise ValueError(f'Unmatched or duplicate condition {key}')
            matrix[key] = run

    plt.rcParams.update({'font.family':'Noto Sans CJK JP','text.color':INK})
    fig = plt.figure(figsize=(15,9.7),facecolor='white')
    ax = fig.add_axes([.035,.145,.93,.612])
    ax.set(xlim=(-2,11.25),ylim=(9.7,-1.18))
    ax.set_axis_off()
    fig.text(.035,.929,'三车探索的决策周期与目标时限',size=22,weight='bold')
    fig.text(.035,.876,'常规 Wi-Fi  ·  每个彩色格代表一次运行。合格轮上方为 T98，下方为相对同图同种子历史 5 秒周期的用时差（仿真秒）。负值表示更快。',size=13,color=SUB)
    for x,(text,bg,fg) in zip((.035,.177,.323,.495,.625,.751,.882),STYLES.values()):
        fig.add_artist(Rectangle((x,.799),.022,.032,transform=fig.transFigure,fc=bg,ec='none'))
        fig.text(x+.029,.815,text,va='center',size=12)

    def label(x,y,text,size=12,color=INK,bold=False):
        ax.text(x,y,text,ha='center',va='center',size=size,color=color,weight='bold' if bold else 'normal')

    label(-1.08,-.72,'周期（仿真秒）',color=SUB)
    label(-1.08,-.25,'标称频率（Hz）',11,SUB)
    for i in range(10):
        label(i+.5,-.72,f'{(i+1)/10:.1f}',14,INK,True)
        label(i+.5,-.25,f'{10/(i+1):.3g}',11,SUB)
    label(10.71,-.72,'历史 5 秒',12,SUB,True)
    label(10.71,-.25,'T98',11,SUB)
    for m,(code,title) in enumerate(MAPS.items()):
        y = 3.21*m
        label(-1.40,y+1.5,title,13,INK,True)
        for seed in range(1,4):
            block = f'{code}{seed}'
            center = y+seed-.5
            label(-.44,center,block,13,SUB,True)
            label(10.71,center,f"{float(history[block]['T98_s']):.2f}",12,SUB)
            for j in range(10):
                kind,first,second = cell(matrix.get((block,100*(j+1))),history[block])
                _,bg,fg = STYLES[kind]
                ax.add_patch(Rectangle((j+.025,center-.457),.95,.914,fc=bg,ec='none'))
                label(j+.5,center-(.175 if second else 0),first,
                      13 if kind in ('ok','late') else 11.6,fg,True)
                if second:
                    label(j+.5,center+.196,second,10.6,fg)
    ax.plot([10.09]*2,[0,9.42],lw=1,c='#ced7dd')
    fig.text(.035,.100,'守时要求每拍均满足宿主计算预算，并赶上实际下一拍。入口超时指等待决策入口确认超时，时钟停滞指仿真时钟未按期推进。',size=11.7,color=SUB)
    fig.text(.035,.058,'新目标传到车端或获 Nav2 接纳时若已满一个周期，车端不授予运动许可。缺闭合凭证时仅记录外层状态。故障可并发，表中仅列主要现象。',size=11.7,color=SUB)
    fig.savefig(OUT/'rate.png',dpi=144)
    plt.close(fig)


if __name__=='__main__':
    main()
