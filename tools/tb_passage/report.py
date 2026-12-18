"""Compare the three Waffle passage conditions on the same six physical fixtures."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

from tools.tb_compare.report import save
from tools.tb_passage.batch import TASK, active, lines, read, schedule


def collect(task, session_base):
    plan = read(task/'plan.json')
    if plan != schedule(task, session_base):
        raise ValueError('Fixed-task plan changed')
    reviews = task/'reviews.jsonl'
    prior = {e['slot']:e for e in lines(reviews)} if reviews.exists() else {}
    progress = lines(task/'progress.jsonl')
    for base, entry in zip(plan['slots'], progress, strict=True):
        slot = active(task,base)
        name = slot['identity']
        if (name,slot['session']) != (entry['identity'],entry['session']):
            raise ValueError(f'{name}: inconsistent execution record')
        if slot != base:
            first = prior[base['identity']]
            if first['state'] != 'STARTUP_FAILURE' or first['successor'] != name:
                raise ValueError(f'{name}: missing startup-failure review')
            yield dict(base, status='STARTUP_FAILURE', reason=first['reason'], replaced=True)
        if entry['state'] == 'REVIEWED_SKIP':
            result = task/name/'result.json'
            startup = result.exists() and read(result).get('smoke_started') is False
            yield dict(slot, status='STARTUP_FAILURE' if startup else 'ENGINEERING_FAILURE',
                       reason=entry['reason'], replaced=False)
            continue
        arm = read(task/'audit'/f'{name}.json')
        if (entry['state'] != 'AUDITED' or not arm['full_window'] or any(arm[k] != v for k,v in slot.items())):
            raise ValueError(f'{name}: unverified window or treatment')
        witness = arm['native_witness'] or {}
        yield dict(arm, status='AUDITED', replaced=False,
                   crossed=sum(v['crossed'] for v in arm['visits']), visit_count=len(arm['visits']),
                   verified_returns=sum(v['lease_verified'] for v in arm['visits']) if arm['discrete_plan'] else None,
                   native_packets=witness.get('packets'), native_last_ns=witness.get('last_sim_ns'),
                   strict_monitor=arm['ros_qualified'] and arm['native_qualified'])


def details(rows, key):
    for row in rows:
        for item in row.get(key,[]):
            fields = dict(identity=row['identity'],block=row['block'],variant=row['variant'])
            if key == 'visits':
                hop = next((h for h in row['handoffs'] if h['to_lease']==item['lease_id']),None)
                fields['previous_handback_to_grant_s'] = hop['handback_to_grant_s'] if hop else None
                fields['previous_occupied_at_grant'] = hop['previous_owner_occupied_at_grant'] if hop else None
            for k,v in item.items():
                fields[k] = json.dumps(v,ensure_ascii=False) if isinstance(v,list) else v
            yield fields


def paired(blocks):
    for block, group in blocks.items():
        for a,b in [('NR','C1'),('NR','C2'),('C1','C2')]:
            left, right = group[a],group[b]
            full = left['status'] == right['status'] == 'AUDITED'
            result = dict(block=block,scenario=left['scenario'],physics_seed=left['physics_seed'],
                          reference=left['identity'],candidate=right['identity'],both_audited=full)
            if full:
                result.update(both_monitors=left['strict_monitor'] and right['strict_monitor'],
                              any_contact=left['positive_contact'] or right['positive_contact'],
                              reference_complete=left['passage_complete'],candidate_complete=right['passage_complete'])
                for name in ('success_count','overlap_s','min_base_gap_m','completion_s'):
                    x,y = left[name],right[name]
                    result['delta_'+name] = y-x if x is not None and y is not None else None
            yield result


def timeline(blocks, path):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D

    colors = dict(tb1='#166c98',tb2='#bd6423',tb3='#7762a8')
    ink = '#153447'
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'text.color':ink,'xtick.color':ink,'ytick.color':ink})
    fig,axes = plt.subplots(2,1,figsize=(15,10))
    fig.subplots_adjust(left=.16,right=.99,top=.84,bottom=.085,hspace=.32)
    fig.text(.036,.94,'三车固定任务的授权与实际占区',fontsize=20,weight='bold')
    fig.text(.036,.897,'细线为授权期，粗线为车体占区，红色阴影为多车共同占区。横轴采用仿真时钟 G，自主从 G20 开始。',fontsize=11)
    fig.legend(handles=[Line2D([],[],color=c,lw=4,label=n) for n,c in colors.items()],
               loc='upper right',bbox_to_anchor=(.97,.977),ncol=3,frameon=False)
    for ax,key,title in zip(axes,'in',('S01  十字交叉口','S02  带侧袋窄道')):
        ax.set_title(title,loc='left',fontsize=13,weight='bold',color=ink,pad=10)
        labels = []
        cols = (149,162,176,190,205)
        for x,label in zip(cols,('动作成功','进出核实','完成秒数','共占秒数','净空 m')):
            ax.text(x,-.91,label,ha='center',va='center',fontsize=10)
        for index in range(1,4):
            group = blocks[key+str(index)]
            for variant in ('NR','C1','C2'):
                row = group[variant]
                y = len(labels)
                labels.append(f"{row['block']} · {row['physics_seed']}   {variant}")
                if index%2:
                    ax.axhspan(y-.49,y+.49,color='#f2f6f9',zorder=-3)
                if row['status'] != 'AUDITED':
                    ax.text(80,y,'启动失败' if row['status']=='STARTUP_FAILURE' else '工程失败',ha='center')
                    continue
                resource = row['resource']
                for pair in resource['simultaneous_base_in_region'].values():
                    for left,right in pair['intervals_g']:
                        ax.fill_between([left,right],y-.42,y+.42,color='#f7c5c4',zorder=0)
                for robot,offset in zip(colors,(-.17,.17,.33)):
                    line = y+offset
                    for v in row['visits']:
                        if v['robot']==robot and v['grant_g'] is not None:
                            end = v['handback_g']
                            ax.plot([v['grant_g'],end if end is not None else 140],[line,line],
                                    color=colors[robot],lw=1,ls='-' if end is not None else '--')
                            ax.plot(v['grant_g'],line,'|',color=colors[robot],ms=7)
                            if end is not None:
                                ax.plot(end,line,'|',color=colors[robot],ms=7)
                    for left,right in resource['base_in_region'][robot]['intervals_g']:
                        ax.plot([left,right],[line,line],color=colors[robot],lw=5,solid_capstyle='butt')
                values = (f"{row['success_count']}/{row['goal_count']}",f"{row['crossed']}/{row['visit_count']}",
                          f"{row['completion_s']:.2f}" if row['completion_s'] is not None else '未完成',
                          f"{row['overlap_s']:.2f}",f"{row['min_base_gap_m']:.3f}")
                for x,value in zip(cols,values):
                    ax.text(x,y,value,ha='center',va='center',fontsize=10)
                if not row['strict_monitor']:
                    labels[-1] += ' *'
                if row['positive_contact']:
                    ax.text(19,y,'!',color='#b12a2a',weight='bold',ha='right',va='center')
        ax.set(xlim=(17,212),ylim=(8.5,-.5),xticks=range(20,141,20),yticks=range(9),yticklabels=labels)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0,pad=6)
        ax.grid(axis='x',color='#dfe8eb',lw=.8)
    fig.text(.035,.024,'虚线表示截止前未交还。星号表示接触监测缺口，感叹号表示实测非地面接触。净空取三车两两间的最小车身间距。',fontsize=10)
    with path.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=145)
    plt.close(fig)


def report(task, session_base, output):
    rows = list(collect(task, session_base))
    blocks = defaultdict(dict)
    for row in rows:
        if not row['replaced']:
            blocks[row['block']][row['variant']] = row
    output.mkdir(parents=True,exist_ok=True)
    nested = {'goals','visits','handoffs','resource','lease_audit','discrete_plan','native_witness','paired_samples'}
    save(output/'attempts.csv',[{k:v for k,v in row.items() if k not in nested} for row in rows])
    for key in ('goals','visits'):
        save(output/f'{key}.csv',list(details(rows,key)))
    save(output/'pairs.csv',list(paired(blocks)))
    timeline(blocks,output/'timeline.png')
    print(len(rows),'attempts',sum(r['status']=='AUDITED' for r in rows),'audited')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',default=TASK.name)
    parser.add_argument('--session-base',type=int,default=2026128300)
    parser.add_argument('--output',required=True,type=Path)
    args = parser.parse_args()
    report(TASK.parent/args.task, args.session_base, args.output)
