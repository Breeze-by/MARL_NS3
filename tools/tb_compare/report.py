"""Summarize the closed Waffle comparison. No simulator, ROS or bag access."""
import argparse
import csv
from collections import Counter, defaultdict
from importlib import import_module
from pathlib import Path
from statistics import mean, median

from tools.tb_compare.audit import check_exit
from tools.tb_compare.batch import REPO, active_slot, lines, read, schedule

# Reuse the measured, boundary-clipped XY distances from the stage-v2 report.
travel = import_module('tools.stage-v2-communication.stage-v2-transport-ppo.compare_policies')
MAPS = dict(z='折线挡墙', w='宽门房间', p='侧龛柱廊', r='环廊房间')
ARMS = tuple(f'F{f}A{a}' for f in range(2) for a in range(4))
DEFAULT = 'F0A0'
AGAINST_DEFAULT = ('F0A2', 'F0A1', 'F0A3', *ARMS[4:])
# F1A0 vs F0A0 already occurs in the comparisons with the default.
CONTRASTS = [(DEFAULT, arm) for arm in AGAINST_DEFAULT] + list(zip(ARMS[1:4], ARMS[5:]))


def identifiers(slot):
    return dict(index=slot['index'], block=slot['block'], identity=slot['identity'],
                session=slot['session'], map=slot['reference'], physics_seed=slot['physics_seed'],
                network_seed=slot['network_seed'], arm=slot['frontier_variant']+slot['assignment_variant'])


def distances(case, proof, hit):
    measured = travel.travel_for_run(case/'trajectories.csv', dict(
        full_qualified=True, actual_window=proof['actual_window'], t95_sim_s=hit))
    result = {}
    for key, label in [('full_window','full_m'), ('before_t95','to_hit_m')]:
        values = {n+'_'+label:r['distance_m'] for n,r in measured[key].items()}
        result['team_'+label] = None if None in values.values() else sum(values.values())
        result.update(values)
    return result


def window(task, slot, entry):
    case = task / slot['identity']
    proof = check_exit(case.relative_to(REPO))
    audit = read(task/'audit'/f'{case.name}.json')
    row = identifiers(slot)
    totals, coverage, contact = audit['totals'], audit['coverage'], audit['contact']
    if not (audit['case'] == case.name and audit['session'] == slot['session']
            and audit['frontier_variant'] + audit['variant'] == row['arm']
            and audit['coordination_variant'] == 'C0' and audit['reference'] == row['map']
            and all(audit['fixed_seeds'][k] == row[k] for k in ('physics_seed', 'network_seed'))
            and audit['full_window'] and totals['decisions'] == 23 and entry['T95_s'] == coverage['T95_s']):
        raise ValueError(f'{case}: work order or action audit mismatch')

    hit = coverage['T95_s']
    status = 'T95_REACHED' if hit is not None else 'UNREACHED'
    if entry['positive_contact']:
        status = 'CONTACT'
    elif not coverage['quality_valid_samples']:
        status = 'NO_VALID_COVERAGE'
    eligible = status in ('T95_REACHED','UNREACHED')
    native = task/'observe'/f'{case.name}.native.jsonl'
    end = next((e for e in lines(native) if e['kind'] == 'native_end'), {}) if native.exists() else {}
    native_status = 'QUALIFIED' if contact['native_qualified'] else 'INCOMPLETE'
    if not end:
        native_status = 'NO_END'
    elif end['packets'] == 0:
        native_status = 'NO_PACKETS'
    guard = read(case/'controller/nav-progress-guard.json')
    stalls = [audit['actions'][e['uuid']] for e in guard['events']
              if e['kind'] == 'stall_failed_target_after_real_canceled']
    if any(a['raw_status'] != 5 for a in stalls):
        raise ValueError(f'{case}: guard cancellation without canceled action')
    row.update(status=status, eligible=eligible, strict=eligible and contact['ros_qualified']
               and contact['native_qualified'], **coverage,
               limited_s=(120. if hit is None else hit) if eligible else None,
               local_union_T95_s=audit['views']['local_union']['T95_s'],
               robot_received_T95_s=audit['views']['robot_received']['T95_s'],
               ros_monitor=contact['ros_qualified'], native_monitor=contact['native_qualified'],
               raw_ros_contacts=entry['raw_ros_contacts'], positive_contact=entry['positive_contact'],
               native_status=native_status, native_end_reason=end.get('reason'),
               native_packets=end.get('packets'), native_last_ns=end.get('last_sim_ns'),
               native_contacts=contact['native'] if end.get('packets') or contact['native'] else None,
               clearance_m=audit['minimum_base_clearance_m'],
               shared_g=audit['shared_navigation'].get('activation_epoch_g'),
               **distances(case, proof, hit),
               **{k:totals.get(k,0) for k in ('decisions','selected','keep','wait','changed','requested',
                                              'accepted','succeeded','canceled','aborted','open_at_cutoff')},
               stalls=len(stalls), stalls_before_T95=None if hit is None else
               sum(round(a['terminal_g']-20,9) < round(hit,9) for a in stalls))
    for robot, data in audit['robots'].items():
        for field in ('selected','wait','accepted','succeeded','canceled','aborted'):
            row[f'{robot}_{field}'] = data.get(field,0)
    return row


def attempts(task):
    plan = read(task/'plan.json')
    if plan != schedule(task.name):
        raise ValueError('Comparison plan differs from the registered design')
    progress = lines(task/'progress.jsonl')
    reviews = task/'reviews.jsonl'
    failed = {r['slot']:r for r in lines(reviews)} if reviews.exists() else {}
    for original, entry in zip(plan['slots'], progress, strict=True):
        slot = active_slot(task, original)
        if (entry['identity'],entry['session']) != (slot['identity'],slot['session']):
            raise ValueError(f'Unexpected attempt: {entry}')
        if slot != original:
            failure = failed[original['identity']]
            if failure['state'] != 'STARTUP_FAILURE' or failure['successor'] != slot['identity']:
                raise ValueError(f'Unregistered retry: {slot["identity"]}')
            yield dict(identifiers(original), status='STARTUP_FAILURE', reason=failure['reason'],
                       replaced=True, eligible=False, strict=False)
        if entry['state'] == 'AUDITED':
            yield dict(window(task, slot, entry), replaced=False)
        elif entry['state'] == 'REVIEWED_SKIP':
            result = task/slot['identity']/'result.json'
            startup = result.exists() and read(result).get('smoke_started') is False
            yield dict(identifiers(slot), status='STARTUP_FAILURE' if startup else 'ENGINEERING_FAILURE',
                       reason=entry['reason'], replaced=False, eligible=False, strict=False)
        else:
            raise ValueError(f'Unfinished attempt: {slot["identity"]}')


def contrasts(blocks):
    for block, group in blocks.items():
        common = all(r['eligible'] for r in group.values())
        for ref, test in CONTRASTS:
            left, right = group[ref], group[test]
            paired = left['eligible'] and right['eligible']
            row = dict(block=block, map=left['map'], physics_seed=left['physics_seed'],
                       reference=ref, candidate=test, reference_id=left['identity'], candidate_id=right['identity'],
                       reference_status=left['status'], candidate_status=right['status'],
                       paired=paired, strict=left['strict'] and right['strict'], common8=common)
            if paired:
                for key in ('limited_s','coverage_last','AUC','team_full_m','team_to_hit_m','stalls','wait'):
                    a, b = left[key], right[key]
                    row['reference_'+key], row['candidate_'+key] = a, b
                    row['delta_'+key] = round(b-a,9) if a is not None and b is not None else None
            yield row


def effects(pairs):
    for ref, test in CONTRASTS:
        rows = [p for p in pairs if p['reference'] == ref and p['candidate'] == test]
        for subset in ('paired','strict','common8'):
            for layout in ('all', *MAPS):
                group = [p for p in rows if p[subset] and (layout=='all' or p['map']==layout)]
                result = dict(reference=ref, candidate=test, subset=subset, map=layout, n=len(group))
                if group:
                    outcomes = Counter((p['reference_status']=='T95_REACHED',p['candidate_status']=='T95_REACHED')
                                       for p in group)
                    times = [p['delta_limited_s'] for p in group]
                    by_map = defaultdict(list)
                    for p in group:
                        by_map[p['map']].append(p['delta_limited_s'])
                    result.update(both_hit=outcomes[True,True], reference_only=outcomes[True,False],
                                  candidate_only=outcomes[False,True], neither_hit=outcomes[False,False],
                                  faster=sum(t < 0 for t in times), tied=times.count(0), slower=sum(t > 0 for t in times),
                                  median_delta_s=median(times), maps=len(by_map),
                                  map_equal_delta_s=mean(map(mean, by_map.values())))
                    for key in ('limited_s','coverage_last','AUC','team_full_m','team_to_hit_m','stalls','wait'):
                        valid = [p for p in group if p['delta_'+key] is not None]
                        if key in ('AUC','team_full_m','team_to_hit_m'):
                            result[key+'_n'] = len(valid)
                        if valid:
                            for prefix in ('reference_', 'candidate_', 'delta_'):
                                result[prefix+key] = mean(p[prefix+key] for p in valid)
                yield result


def save(path, rows):
    with path.open('x', newline='') as stream:
        cols = list(dict.fromkeys(k for row in rows for k in row))
        writer = csv.DictWriter(stream, fieldnames=cols)
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})


def plot(blocks, pairs, output):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.patches import Rectangle

    ink = '#17354a'
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'text.color':ink,'xtick.color':ink,'ytick.color':ink})
    fig, ax = plt.subplots(figsize=(12.5,8.5))
    fig.subplots_adjust(left=.235, right=.98, top=.83, bottom=.105)
    fig.text(.03,.935,'三车探索达到中央 95% 覆盖的用时',fontsize=19,weight='bold')
    fig.text(.03,.89,'每行共享地图、起点和物理种子。数字为仿真秒，越小越快。首列为默认配置。',fontsize=11)
    colors = LinearSegmentedColormap.from_list('time',['#d0eee4','#f1f5f4','#ffd5a4'])
    labels = []
    for i,(block, group) in enumerate(sorted(blocks.items(),key=lambda x:('zwpr'.index(x[0][0]),x[0][1]))):
        labels.append(f'{MAPS[block[0]]}   {block}  ·  {group[DEFAULT]["physics_seed"]}')
        for j,arm in enumerate(ARMS):
            row = group[arm]
            if row['eligible']:
                hit = row['T95_s']
                label = '未达' if hit is None else f'{hit:.2f}'
                color = '#f6b9aa' if hit is None else colors(hit/120.)
                if not row['strict']:
                    label += ' *'
            else:
                label = {'CONTACT':'接触','NO_VALID_COVERAGE':'缺测',
                         'STARTUP_FAILURE':'启动失败','ENGINEERING_FAILURE':'工程失败'}[row['status']]
                color = '#e0e5ec'
            ax.add_patch(Rectangle((j-.5,i-.5),1,1,facecolor=color,edgecolor='white',lw=1.7))
            ax.text(j,i,label,ha='center',va='center',fontsize=11,weight='bold' if not j else 'normal')
    ax.set(xlim=(-.5,7.5),ylim=(11.5,-.5),xticks=range(8),xticklabels=ARMS,yticks=range(12),yticklabels=labels)
    ax.xaxis.tick_top()
    ax.tick_params(length=0,pad=8)
    ax.spines[:].set_visible(False)
    for y in (2.5,5.5,8.5):
        ax.axhline(y,color=ink,lw=1)
    fig.text(.03,.035,'未达表示完整运行 120 秒仍未达到 T95。星号表示至少一路接触监测不完整，接触情况不能完全确认。',fontsize=10)
    with (output/'t95.png').open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(1,5,figsize=(14,6),sharex=True,sharey=True)
    fig.subplots_adjust(left=.09,right=.985,top=.76,bottom=.16,wspace=.12)
    fig.text(.035,.925,'各组合相对默认 F0A0 的限制用时差',fontsize=18,weight='bold')
    fig.text(.035,.855,'每个圆点代表一个同图同种子配对，菱形为配对均值。向左为更快，向右为更慢。',fontsize=11)
    direct = [p for p in pairs if p['reference']==DEFAULT and p['paired']]
    limit = max([10]+[abs(p['delta_limited_s']) for p in direct])*1.12
    for ax,layout in zip(axes,(*MAPS,'all')):
        ax.set_title(MAPS.get(layout,'四图合计'),fontsize=12,color=ink)
        ax.axvline(0,color='#9eafba',lw=1)
        for i,arm in enumerate(AGAINST_DEFAULT):
            data = [p['delta_limited_s'] for p in direct if p['candidate']==arm and layout in (p['map'],'all')]
            if i%2==0:
                ax.axhspan(i-.48,i+.48,color='#f2f5f7',zorder=-1)
            if data:
                for j,value in enumerate(data):
                    ax.scatter(value,i+((j%3)-1)*.17,c='#628da6',s=24,alpha=.75)
                ax.scatter(mean(data),i,marker='D',edgecolor='white',c='#b84c21',s=69,zorder=4)
            else:
                ax.text(0,i,'无配对',ha='center',va='center',fontsize=9)
        ax.set(xlim=(-limit,limit),ylim=(6.5,-.5),yticks=range(7),yticklabels=AGAINST_DEFAULT)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
    fig.text(.035,.04,'横轴为候选减默认的仿真秒数。完整未达取 120 秒，缺测和不合格不填值。每个有效配对等权。',fontsize=10)
    with (output/'differences.png').open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)


def report(task, output):
    rows = list(attempts(task))
    exits = (e for e in lines(task/'execution.jsonl') if e['state'] == 'HOST_EXITED')
    blocks = defaultdict(dict)
    # A recorder can fail on shutdown after writing a complete source-stamp trace.
    # Report the actual exit codes independently of the registered monitoring gate.
    for row, event in zip(rows, exits, strict=True):
        if event['slot'] != row['identity']:
            raise ValueError(f"Unexpected physical attempt: {event['slot']}")
        row.update(host_returncode=event['returncode'], observer_returncode=event['observer_returncode'],
                   native_observer_returncode=event['native_observer_returncode'])
        if not row['replaced']:
            blocks[row['block']][row['arm']] = row
    pairs = list(contrasts(blocks))
    output.mkdir(parents=True, exist_ok=True)
    save(output/'attempts.csv',rows)
    save(output/'pairs.csv',pairs)
    save(output/'effects.csv',list(effects(pairs)))
    plot(blocks,pairs,output)
    print(len(rows),'attempts',dict(Counter(r['status'] for r in rows)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', default='tbcmp15')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    report(REPO/'local-runs'/args.task,args.output)
