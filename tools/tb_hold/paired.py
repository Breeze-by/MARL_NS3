"""Compare audited, matched Wi-Fi map-delay orders. All times use simulation seconds.

Run from the project root with a schedule.csv and an output directory.
The execution log beside the schedule determines which attempts are closed.
The first two entries per block define pairs.csv. A single separate retest
per engineering failure may enter pairs-retest.csv. No original is removed.
Delta is delayed minus control. A budget miss contributes 120 s only to the
restricted time. T98_source_g is the oldest input of the qualifying merged
map. The Wi-Fi worker uses wifi_seed, distinct from the generic work
order field network_seed. first_sent_xy contains the actual goal requests
at the first decision, including requests that may later be rejected.
After-first counts include only newly accepted goal UUIDs from decisions
2 onward. KEEP actions never enter them. Windows can differ in length.
"""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import fmean, median

from tools.tb_comm.metrics import ROBOTS, measure
from tools.tb_comm.summarize import classify
from tools.tb_wifi.design import VALID, restricted
from .report import STUDY, read, report


def first_sent_xy(audit):
    first = {a['robot']:[round(x,6) for x in a['goal']] for a in audit['actions'].values()
             if a['decision_id']==1}
    return json.dumps(first,sort_keys=True)


def decisions(case, audit):
    held = [s for s in report(case.parent)['held_map_slots'] if '/merge_map' in s['held_stamps']]
    accepted = [a for a in audit['actions'].values() if a['accepted']]
    later = Counter(a['robot'] for a in accepted if a['decision_id']>1)
    data = dict(old_map_decisions=len(held), old_map_accepted=sum(len(s['accepted']) for s in held),
                accepted=len(accepted), first_sent_xy=first_sent_xy(audit),
                first_accepted=sum(a['decision_id']==1 for a in accepted),
                after_first_robots=len(later))
    for robot in ROBOTS:
        data[robot+'_after_first_accepted'] = later[robot]
    hit = audit['coverage']['t98']
    if hit:
        sample = read(case/'central-map-capture/index.json')['samples'][hit['seq']]
        if (sample['cdr_file']!=hit['cdr_file'] or not sample['source_stamp_available']
                or sample['capture_node_sim_ns']!=hit['capture_node_sim_ns']):
            raise ValueError(f'{case}: unmatched T98 source')
        data.update(T98_source_g=sample['source_stamp_ns']/1e9,
                    T98_map_age_s=(sample['capture_node_sim_ns']-sample['source_stamp_ns'])/1e9)
    return data


def audited(task, slot, event, *, review=False):
    """Read a finished order, retaining original audit failures for either study."""
    row = dict(slot, state=event.get('state','PLANNED'))
    if row['state'] not in ('AUDITED','REVIEW'):
        return dict(row,outcome='pending'),None,None,None
    case = task/slot['case']
    path = task/'audit'/f'{case.name}.json'
    audit = read(path) if path.exists() else {}
    path = task/('comm-review' if review else 'comm-audit')/path.name
    comm = read(path) if path.exists() else {}
    intervention = 'map_delay_s' if 'map_delay_s' in slot else 'arm'
    if (any(event[k]!=slot[k] for k in ('position','block','session',intervention))
            or any(d['session']!=slot['session'] or d['case']!=case.name for d in (audit,comm) if d)):
        raise ValueError(f'{task}: evidence differs from schedule')
    if review:
        original = read(task/'comm-audit'/path.name)
        progress = read(task/'progress.jsonl')
        if (row['state']!='REVIEW' or original['state']!='FAILED' or comm['original_state']!='FAILED'
                or comm['review'] not in ('association-history-v1','in-flight-segment-v1')
                or comm['original_error']!=original['error'] or progress['state']!='AUDITED'
                or progress['session']!=slot['session'] or progress['identity']!=case.name
                or any(original[k]!=comm[k] for k in ('case','session','tb_wifi','tb_comm'))):
            raise ValueError(f'{task}: mismatched independent review')
        row.update(review=comm['review'],original_comm_state=original['state'],
                   review_state=comm['state'],review_file=str(path))
    verified = (review or row['state']=='AUDITED') and comm.get('state')=='VERIFIED'
    details = measure(case,qualified=verified)
    outcome = classify(audit,details)
    continuity = audit.get('gateway',{}).get('continuity',{}).get('errors',[])
    reason = (' | '.join(continuity) or details['run_error'] or comm.get('error')
              or (json.dumps(audit['launch_child_failures']) if audit.get('launch_child_failures') else None)
              or (None if review else event.get('error')))
    row.update(outcome=outcome, error=reason,
               hazard=details['hazard'], positive_contact=audit.get('positive_contact'),
               ros_qualified=audit.get('contact',{}).get('ros_qualified'),
               native_qualified=audit.get('contact',{}).get('native_qualified'))
    if outcome not in VALID:
        for key in ('T95_s','T98_s'):
            row['excluded_'+key] = audit.get('coverage',{}).get(key)
        return row,None,None,None
    ready = read(task/'ready'/path.name)
    wifi = ready['tb_wifi']
    if (ready['tb_hold']!=STUDY or wifi!=comm['tb_wifi'] or wifi['mode']!=slot['arm']
            or wifi['manual_loss'] or wifi['manual_delay_s'] or ready['tb_t98']['decision_period_s']!=5
            or audit['fixed_seeds']!=ready['fixed_seeds'] or wifi['seed']!=slot['physics_seed']
            or audit['fixed_seeds']['physics_seed']!=slot['physics_seed']):
        raise ValueError(f'{task}: unexpected study, radio or seeds')
    row.update(map=audit['map'], wifi_seed=wifi['seed'], **audit['fixed_seeds'])
    if 'map_delay_s' in slot:
        delay = comm['evidence']['map_delay']
        if (slot['arm']!='good' or delay['map_delay_ns']!=slot['map_delay_s']*10**9
                or ready['map_delay_ns']!=delay['map_delay_ns']):
            raise ValueError(f'{task}: unexpected map delay')
        row.update(map_frames=delay['in_window'], added_mean_s=delay['added_s'].get('mean'),
                   map_delivery_mean_s=delay['delay_s'].get('mean'), **decisions(case,audit))
    for key in ('window_s','map_age_n','map_age_mean_s','map_age_median_s','map_age_max_s',
                'deferred_decisions','wait','keep','motion_m'):
        row[key] = details[key]
    for key in ('T95_s','T98_s'):
        row[key] = audit['coverage'][key]
    row['restricted_s'] = restricted(row)
    return row,audit,ready,comm['evidence']


def compare(root, group):
    base,late = sorted(group,key=lambda r:r['map_delay_s'])
    if (base['map_delay_s']!=0 or late['map_delay_s']<=0 or base['case']!=late['case']
            or base['physics_seed']!=late['physics_seed']):
        raise ValueError(f"Unmatched schedule for {base['block']}")
    row = dict(block=base['block'], physics_seed=base['physics_seed'], map_delay_s=late['map_delay_s'],
               control=base['task'], delayed=late['task'], control_status=base['outcome'],
               delayed_status=late['outcome'], qualified=all(r['outcome'] in VALID for r in group))
    if not row['qualified']:
        return row
    a,b = [read(root/r['task']/'ready'/f"{r['case']}.json") for r in (base,late)]
    if (any(a[k]!=b[k] for k in ('common_start_xy_yaw','world_sha256','fixed_seeds','exp05_maps','tb_comm'))
            or dict(a['tb_wifi'],session=b['tb_wifi']['session'])!=b['tb_wifi']):
        raise ValueError(f"Unmatched geometry, navigation, radio or seeds for {base['block']}")
    row['first_sent_same'] = base['first_sent_xy']==late['first_sent_xy']
    for key in ('T95_s','T98_s','restricted_s','T98_map_age_s','T98_source_g','map_age_mean_s',
                'accepted','after_first_robots'):
        if base.get(key) is not None and late.get(key) is not None:
            row['delta_'+key] = round(late[key]-base[key],6)
    diff = row['delta_restricted_s']
    row['direction'] = 'slower' if diff>0 else 'faster' if diff<0 else 'tie'
    return row


def with_retests(group, size=2, key='map_delay_s'):
    selected = {r[key]:r for r in group[:size]}
    for retry in group[size:]:
        old = selected[retry[key]]
        if (old['outcome']!='engineering_error' or 'retest_of' in old
                or any(old[k]!=retry[k] for k in ('case','arm','physics_seed'))
                or any(old[k]==retry[k] for k in ('task','session'))):
            raise ValueError(f"Unexpected retest {retry['task']}")
        retry['retest_of'] = old['task']
        selected[retry[key]] = retry
    return list(selected.values())


def write(path, rows):
    with path.open('w',newline='') as stream:
        columns = dict.fromkeys(k for row in rows for k in row)
        writer = csv.DictWriter(stream,fieldnames=list(columns),lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in row.items()})


def summarize(schedule, output):
    root = schedule.parent.parent
    with schedule.open() as stream:
        slots = list(csv.DictReader(stream))
    with schedule.with_name('execution.jsonl').open() as stream:
        events = {e['task']:e for e in map(json.loads,stream)}
    attempts,groups = [],{}
    for slot in slots:
        for key in ('position','session','physics_seed','map_delay_s'):
            slot[key] = int(slot[key])
        task = root/slot['task']
        row,_,_,_ = audited(task,slot,events.get(task.name,{}))
        attempts.append(row)
        groups.setdefault(slot['block'],[]).append(row)
    primary = [compare(root,g[:2]) for g in groups.values()]
    cohorts = {'pairs.csv':primary}
    if any(len(g)>2 for g in groups.values()):
        cohorts['pairs-retest.csv'] = [compare(root,with_retests(g)) for g in groups.values()]
    output.mkdir(parents=True,exist_ok=True)
    write(output/'attempts.csv',attempts)
    for name,pairs in cohorts.items():
        write(output/name,pairs)
        print(name)
        print_summary(pairs)


def print_summary(pairs):
    for layout in [*dict.fromkeys(p['block'][0] for p in pairs),'all']:
        planned = [p for p in pairs if layout=='all' or p['block'][0]==layout]
        delta = [p['delta_restricted_s'] for p in planned if p['qualified']]
        print(layout, f'{len(delta)}/{len(planned)} paired',
              f'slower={sum(d>0 for d in delta)} faster={sum(d<0 for d in delta)} tie={delta.count(0)}',
              f'mean={fmean(delta):+.2f} s median={median(delta):+.2f} s' if delta else '')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('schedule',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    summarize(args.schedule,args.output)
