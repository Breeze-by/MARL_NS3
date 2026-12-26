"""Offline comparison of adjacent compact and light runs in tblt25 only.

Use /usr/bin/python3 -B -m tools.tb_light.report from the project root.
Each group is one arm, layout and seed. Positive deltas mean light minus
compact. A complete T98 miss contributes 120 s only to restricted_s.
Failures and supplemental attempts retain separate identities. Primary and
with_retests summaries overlap and must never be pooled.

Task outcomes, MR3 admission rates and robot-port counts are from each
run's own [G20, end) window. Common motion and network metrics stop at the
earlier end. Traffic is MR3 with headers, excluding supervision and lower
layers. A publication, a TCP admission and a receipt have different clocks.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import fmean, median

from tools.tb_comm.metrics import NS, ROBOTS
from tools.tb_compact.report import delivery, load
from tools.tb_hold import traffic, wireless
from tools.tb_hold.paired import audited, first_sent_xy, read, write
from tools.tb_wifi.design import VALID

ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/'local-runs/tblt25'
PROFILES = ('compact','light')
FULL = ('T95_s','T98_s','restricted_s','hz','mbps','uplink_mbps','downlink_mbps',
        'feedback_hz','tf_hz','feedback_mbps','tf_mbps','requested','local_accepted',
        'acceptance_replies','accept_reply_median_s','local_accept_median_s',
        'succeeded','open_at_cutoff','map_age_mean_s')
COMMON = ('hz','mbps','p95_s','jitter_s','worst_car_gap_s','tcp_retx','mac_retries',
          'distance_m','stationary_fraction','active_s','active_stationary_s',
          'no_goal_stationary_s','longest_stationary_s','stall_canceled','stale_mask_events')


def common_rates(case,stop):
    """Count admissions even if receipt was after this common cutoff."""
    frames = size = 0
    end = round(stop*NS)
    with (case/'wifi/txrx.csv').open() as stream:
        reader = csv.reader(stream)
        next(reader)
        for f in reader:
            if f[4]!='0' and 20*NS<=int(f[7])<end:
                frames += 1
                size += int(f[6])
    return dict(hz=frames/(stop-20),mbps=size*8e-6/(stop-20))


def attempt(slot,event,flows,filters,motion):
    task = STUDY.parent/slot['task']
    case = task/slot['case']
    if event and event['profile']!=slot['profile']:
        raise ValueError(f'{task}: unexpected profile')
    row,audit,ready,proof = audited(task,slot,event)
    if row['outcome']=='pending':
        return row,None
    result = read(case/'result.json') if (case/'result.json').exists() else {}
    row.update(end_reason=result.get('end_reason'),started=result.get('smoke_started'),
               observed_stop=result.get('observed_stop'),elapsed_s=result.get('sim_elapsed'),
               requests_closed=result.get('final_request_ownership',{}).get('closed'))
    if not audit:
        host_exit = task/f"{case.name}.host-exit.json"
        if host_exit.exists():
            exits = read(host_exit)['controlled_time']['exits']
            row.update({name+'_exit':code for name,code in exits.items()})
            failed = [f'{name} exit {code}' for name,code in exits.items() if code]
            if failed and not result.get('error'):
                row['error'] = ', '.join(failed)
        if row['error']=='Network gateway receipt stale':
            row['outcome']='host_watchdog'
        return row,None
    profile = row['profile']
    if (ready['tb_light']['profile']!=profile or proof['light']['profile']!=profile
            or ready.get('map_delay_ns') is not None or ready['tb_comm']['arm']!='d0'):
        raise ValueError(f'{task}: unexpected study settings')
    row.update(end_g=audit['actual_window']['end'],first_sent_xy=first_sent_xy(audit))
    delivery(task,row)
    window,items = traffic.measure(row)
    row.update(window)
    grid = proof['compact']
    if grid['wire_mr3_bytes']!=row['mr3_bytes'] or grid['business_frames']!=row['frames']:
        raise ValueError(f'{task}: different admission accounting')
    row.update({k:grid[k] for k in ('checked_frames','compressed_frames','raw_mr3_bytes')})
    flows.extend(dict(f,profile=profile) for f in items)
    tags = {k:row[k] for k in ('task','block','arm','profile','retest_of')}
    for purpose in ('tf','feedback'):
        family = [f for f in items if f['purpose']==purpose]
        for key in ('hz','mbps'):
            row[purpose+'_'+key] = sum(f[key] for f in family)
        total = Counter()
        for robot,ports in proof['light']['robots'].items():
            stat = ports[purpose]
            filters.append(dict(tags,robot=robot,purpose=purpose,window_s=row['window_s'],**stat))
            total.update(stat)
        row.update({purpose+'_'+key:total[key] for key in ('arrived','filtered','published')})
    track = wireless.tracks(case,audit)

    def segment(label,stop):
        cars = [dict(tags,window=label,**track(robot,20,stop,split_motion=True)) for robot in ROBOTS]
        for c in cars:
            c['active_moving_s'] = c['active_s']-c['active_stationary_s']
        motion.extend(cars)
        if label!='full' and stop==row['end_g']:
            return row
        stats = wireless.network(case,stop,False,proof if label=='full' else None)
        del stats['burst_interval_receipts']
        stats.update(wireless.team(cars))
        if label!='full':
            stats.update(common_rates(case,stop))
        return stats

    row.update(segment('full',row['end_g']))
    return row,(ready,segment)


def pair(a,b,traces):
    valid = a['outcome'] in VALID and b['outcome'] in VALID
    record = dict(arm=a['arm'],block=a['block'],physics_seed=a['physics_seed'],qualified=valid)
    for r in (a,b):
        p = r['profile']
        record[p] = r['task']
        record[p+'_status'] = r['outcome']
        record[p+'_retest_of'] = r['retest_of']
    if not valid:
        return record
    (x,base),(y,light) = [traces[r['task']] for r in (a,b)]
    if (a['case']!=b['case'] or any(x[k]!=y[k] for k in (
            'common_start_xy_yaw','world_sha256','fixed_seeds','exp05_maps','behavior_contract',
            'tb_hold','tb_compact','tb_comm')) or dict(x['tb_wifi'],session=b['session'])!=y['tb_wifi']):
        raise ValueError(f'Unmatched communication or navigation settings: {record}')
    stop = min(a['end_g'],b['end_g'])
    record.update(common_end_g=stop,common_s=stop-20,first_sent_same=a['first_sent_xy']==b['first_sent_xy'])
    label = a['task']+'-'+b['task']
    for prefix,keys,left,right in [('',FULL,a,b),('common_',COMMON,base(label,stop),light(label,stop))]:
        for k in keys:
            name = prefix+k
            record['compact_'+name],record['light_'+name] = left[k],right[k]
            if left[k] is not None and right[k] is not None:
                record['delta_'+name] = right[k]-left[k]
    for k in ('hz','mbps','common_hz','common_mbps'):
        record['saved_'+k+'_fraction'] = -record['delta_'+k]/record['compact_'+k]
    return record


def summarize(cohort,arm,selected,comparisons):
    pairs = [p for p in comparisons if p['cohort']==cohort and p['arm']==arm and p['qualified']]
    row = dict(cohort=cohort,arm=arm,planned=len(selected)//2,paired=len(pairs))
    for p in PROFILES:
        runs = [r for r in selected if r['profile']==p]
        valid = [r for r in runs if r['outcome'] in VALID]
        counts = Counter(r['outcome'] for r in runs)
        for status in (*VALID,'protection','host_watchdog','missing_data','engineering_error','pending'):
            row[p+'_'+status] = counts[status]
        row[p+'_qualified'] = len(valid)
        row[p+'_positive_contact'] = sum(r.get('positive_contact') is True for r in runs)
        row[p+'_contact_unassessed'] = sum(r.get('positive_contact') is None for r in runs)
        row[p+'_t95'] = sum(r['T95_s'] is not None for r in valid)
        row[p+'_retests'] = sum(bool(r['retest_of']) for r in runs)
        for key in ('requested','local_accepted','acceptance_replies','succeeded','frames','mr3_bytes',
                    'tf_arrived','tf_filtered','tf_published','feedback_arrived','feedback_filtered','feedback_published'):
            row[p+'_'+key] = sum(r[key] for r in valid)
    if not pairs:
        return row
    diff = [p['delta_restricted_s'] for p in pairs]
    row.update(slower=sum(d>0 for d in diff),faster=sum(d<0 for d in diff),ties=diff.count(0))
    for k in (*FULL,*('common_'+name for name in COMMON)):
        matched = [p for p in pairs if 'delta_'+k in p]
        if k in ('T95_s','T98_s'):
            row['both_'+k] = len(matched)
            for side in PROFILES:
                row[side+'_matched_'+k] = sum(p[side+'_'+k] is not None for p in pairs)
        if matched:
            for side in (*PROFILES,'delta'):
                row['mean_'+side+'_'+k] = fmean(p[side+'_'+k] for p in matched)
            row['median_delta_'+k] = median(p['delta_'+k] for p in matched)
    for k in ('hz','mbps','common_hz','common_mbps'):
        row['mean_saved_'+k+'_fraction'] = fmean(p['saved_'+k+'_fraction'] for p in pairs)
    return row


def main(output):
    events = {e['task']:e for e in map(json.loads,(STUDY/'execution.jsonl').open())}
    attempts,flows,filters,motion,pairs,summaries = [],[],[],[],[],[]
    traces,groups,cache = {},defaultdict(list),{}
    for slot in load(STUDY/'schedule.csv'):
        for k in ('position','session','physics_seed'):
            slot[k] = int(slot[k])
        group = groups[slot['arm'],slot['block']]
        old = next((r for r in reversed(group) if r['profile']==slot['profile']),None)
        if old and (old['outcome']!='engineering_error' or old['retest_of'] or
                    old['physics_seed']!=slot['physics_seed'] or old['session']==slot['session']):
            raise ValueError(f"Invalid supplementary attempt {slot['task']}")
        slot['retest_of'] = old['task'] if old else ''
        row,context = attempt(slot,events.get(slot['task'],{}),flows,filters,motion)
        group.append(row)
        attempts.append(row)
        traces[row['task']] = context
    for cohort in ('primary','with_retests'):
        for arm in ('good','load:240'):
            selected = []
            for (mode,_),group in groups.items():
                if mode!=arm:
                    continue
                rows = group if cohort=='with_retests' else group[:2]
                a,b = [next(r for r in reversed(rows) if r['profile']==p) for p in PROFILES]
                selected.extend((a,b))
                key = a['task'],b['task']
                if key not in cache:
                    cache[key] = pair(a,b,traces)
                pairs.append(dict(cohort=cohort,**cache[key]))
            summaries.append(summarize(cohort,arm,selected,pairs))
    output.mkdir(parents=True,exist_ok=True)
    for name,items in [('attempts',attempts),('pairs',pairs),('summary',summaries),('motion',motion),
                      ('flows',flows),('filters',filters)]:
        write(output/f'{name}.csv',items)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output',type=Path,default=ROOT/'results/tb-light')
    main(cli.parse_args().output)
