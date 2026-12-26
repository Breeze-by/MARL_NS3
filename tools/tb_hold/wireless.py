"""Offline paired motion and native Wi-Fi evidence for closed hold orders.

Times are simulation seconds. Each treatment is paired independently with
its own block's control. Coverage uses each complete observation window.
Paired motion and transport use [G20, earlier autonomous end). Burst rows
cover G25.50–26.30 in both arms. For roaming, each car's matched interval
ends at bidirectional TCP recovery after the last observed AP4 association.
first_after denotes the first TCP receipt after the first association;
after denotes the first TCP receipt after the last association; fresh
requires a new admission after the last association.
These are transport events. Neither proves consumer use.
Independent communication reviews never replace the original outcomes.
"""
import argparse
from collections import defaultdict
import csv
from itertools import pairwise
import json
import math
from pathlib import Path
from statistics import fmean, median

from tools.tb_comm.metrics import NS, ROBOTS
from tools.tb_wifi.design import VALID
from .paired import audited, first_sent_xy, read, with_retests, write


START = 20
BURST = (25.5,26.3)
DUAL = ('dual','roam')
SINGLE = ('good','load:240','burst')


def network(case, stop, dual, evidence=None):
    """Native admission to complete TCP receipt. Exclude channel zero.

    Jitter is the mean absolute change of latency between adjacent frames
    within a (robot, direction, flow) stream, pooled over those differences.
    Silence is computed on receipt times alone, including both boundaries.
    """
    directory = case/'wifi'
    start,end = START*NS,round(stop*NS)
    last = [start]*4
    gaps = [0]*4
    delays,previous = [],{}
    changes = jitter = burst_rx = 0
    with (directory/'txrx.csv').open() as stream:
        rows = csv.reader(stream)
        next(rows)
        for _,flow,src,_,channel,_,_,capture,_,rx,_,_ in rows:
            ch,t = int(channel),int(rx)
            if t>=end:
                break
            if not ch or t<start:
                continue
            burst_rx += BURST[0]*NS<=t<BURST[1]*NS
            for i in (0,ch):
                gaps[i] = max(gaps[i],t-last[i])
                last[i] = t
            admitted = int(capture)
            if admitted<start:
                continue
            delta = t-admitted
            delays.append(delta)
            key = ch,src,flow
            if key in previous:
                jitter += abs(delta-previous[key])
                changes += 1
            previous[key] = delta
    delays.sort()
    p95 = delays[(95*len(delays)-1)//100]/NS
    gaps = [max(g,end-t)/NS for g,t in zip(gaps,last)]
    # Counters in ticks.csv accumulate from G20. Node 4 is either the
    # competing UDP station or a second AP, never both in these studies.
    ticks = {}
    with (directory/'ticks.csv').open() as stream:
        for row in csv.DictReader(stream):
            if int(row['end_ns'])>end:
                break
            ticks[int(row['node'])] = row
    devices = range(5 if dual else 4)
    totals = {k:sum(int(ticks[i][k]) for i in devices)
              for k in ('data_mpdu','retries','mac_drop','tcp_retx')}
    horizon = int(ticks[0]['end_ns'])
    if evidence is not None:
        timing = evidence['admit_to_tcp_s']
        radio = evidence['air']['radio']
        if (len(delays)!=timing['n'] or p95!=timing['p95'] or horizon!=radio['end_ns']
                or any(v!=radio['ap_and_robots'][k] for k,v in totals.items())):
            raise ValueError(f'{case}: native counters disagree with the audit')
    return dict(tcp_frames=len(delays),p95_s=p95,jitter_s=jitter/changes/NS,
                team_gap_s=gaps[0],worst_car_gap_s=max(gaps[1:]),
                **{robot+'_gap_s':gaps[i] for i,robot in enumerate(ROBOTS,1)},
                burst_interval_receipts=burst_rx,radio_end_g=horizon/NS,
                mac_attempts=totals['data_mpdu'],mac_retries=totals['retries'],
                mac_retry_fraction=totals['retries']/totals['data_mpdu'],
                mac_drops=totals['mac_drop'],tcp_retx=totals['tcp_retx'],
                competitor_attempts=0 if dual else int(ticks[4]['data_mpdu']))


def movement(track, active, stale, start, end, *, split_motion=False):
    """Clip independent XY line segments, time the left velocity sample.

    Match tb_comm.metrics for stillness and the 0.30 s observation limit.
    Gaps break a stationary run. No accepted goal includes pending requests
    and the interval before the first assignment.
    """
    observed = distance = turn = still = run = longest = active_s = active_still = 0.
    stale_samples = moving_stale = 0
    translation = turn_only = 0.
    for (t,x,y,v,w),(u,x2,y2,_,_) in pairwise(track):
        lo,hi = max(start,t),min(end,u)
        if hi<=lo:
            continue
        if u-t>.30+1e-9:
            run = 0.
            continue
        dt = hi-lo
        observed += dt
        distance += math.hypot(x2-x,y2-y)*dt/(u-t)
        turn += abs(w)*dt
        owned = sum(max(0,min(hi,b)-max(lo,a)) for a,b in active)
        active_s += owned
        stopped = v<.01 and abs(w)<.03
        if stopped:
            still += dt
            active_still += owned
            run += dt
            longest = max(longest,run)
        else:
            run = 0.
            if v>=.01:
                translation += dt
            else:
                turn_only += dt
        if (start<=t and any(a<=t<b for a,b in stale) and any(a<=t<b for a,b in active)):
            stale_samples += 1
            moving_stale += not stopped
    parts = dict(translation_s=translation,turn_only_s=turn_only) if split_motion else {}
    return dict(observed_s=observed,distance_m=distance,abs_rotation_rad=turn,**parts,
                stationary_s=still,stationary_fraction=still/observed if observed else None,
                longest_stationary_s=longest,active_s=active_s,active_stationary_s=active_still,
                active_stationary_fraction=active_still/active_s if active_s else None,
                no_goal_s=observed-active_s,no_goal_stationary_s=still-active_still,
                active_stale_samples=stale_samples,moving_stale_samples=moving_stale)


def tracks(case, audit):
    points = defaultdict(list)
    with (case/'trajectories.csv').open() as stream:
        for r in csv.DictReader(stream):
            points[r['robot']].append(tuple(float(r[k]) for k in ('sim_s','x','y','speed_xy','angular_z')))
    guard = read(case/'controller/nav-progress-guard.json')
    canceled = {e['uuid'] for e in guard['events'] if e['kind']=='stall_failed_target_after_real_canceled'}

    def robot_motion(robot, start, end, *, split_motion=False):
        motion = audit['gateway']['robots'][robot]['ports']['motion']
        events = motion['events']
        revoke = {e['uuid']:e['sim_ns']/NS for e in events if e['kind']=='revoked'}
        replace = {e['previous_ns']:e['sim_ns']/NS for e in events if e['kind']=='held_mask_replaced'}
        active = [(e['sim_ns']/NS,revoke[e['uuid']]) for e in events if e['kind']=='accepted']
        stale = [(e['sim_ns']/NS,replace.get(e['mask_ns'],end)) for e in events if e['kind']=='stale_motion_mask']
        actions = {uid:a for uid,a in audit['actions'].items() if a['robot']==robot}
        commands = [e for e in events if e['kind']=='command_with_stale_mask' and start<=e['sim_ns']/NS<end]
        return dict(robot=robot,start_g=start,end_g=end,
                    requests=sum(start<=a['request_g']<end for a in actions.values()),
                    accepted=sum(start<=t<end for t,_ in active),
                    stall_canceled=sum(a['observer_outcome']=='canceled' and start<=a['terminal_g']<end
                                       for uid,a in actions.items() if uid in canceled),
                    stale_mask_events=sum(start<=t<end for t,_ in stale),
                    stale_commands=len(commands),
                    stale_command_max_age_s=max((e['age_ns']/NS for e in commands),default=None),
                    **movement(points[robot],active,stale,start,end,split_motion=split_motion))
    return robot_motion


def team(rows):
    metrics = {k:sum(r[k] for r in rows) for k in (
        'observed_s','distance_m','stationary_s','active_s','active_stationary_s','no_goal_stationary_s',
        'requests','accepted','stall_canceled','stale_mask_events','stale_commands',
        'active_stale_samples','moving_stale_samples')}
    metrics['stationary_fraction'] = metrics['stationary_s']/metrics['observed_s']
    metrics['longest_stationary_s'] = max(r['longest_stationary_s'] for r in rows)
    return metrics


def handovers(row, roam):
    """For dual, report the corresponding reference instants without a block."""
    switched = row['arm']=='roam'
    for robot,ev in roam['robots'].items():
        at = ev['switch_ns']
        data = dict(task=row['task'],block=row['block'],arm=row['arm'],robot=robot,
                    audit_basis=row.get('review','original'),
                    reference_g=at/NS,blocked_g=at/NS if switched else None,
                    old_bssid=roam['ap0'],new_bssid=roam['ap4'] if switched else None,
                    initial_assoc_g=ev['initial_ns']/NS,
                    deassoc_g=ev['deassoc_ns']/NS if switched else None,
                    first_assoc_g=ev['reassoc_ns']/NS if switched else None,
                    stable_assoc_g=ev['stable_reassoc_ns']/NS if switched else None,
                    ap4_joins=sum(e['event']=='Assoc' and e['bssid']==roam['ap4'] for e in ev['events']),
                    history=json.dumps(ev['events'],separators=(',',':')))
        for direction in ('up','down'):
            link = ev[direction]
            reference = ev['stable_reassoc_ns'] or at
            data[direction+'_after_in_flight'] = link['after']['capture_ns']<reference
            data[direction+'_after_rx_begin_g'] = link['after_segment']['rx_begin_ns']/NS
            data[direction+'_after_rx_began_before_reference'] = link['after_segment']['rx_begin_ns']<reference
            data[direction+'_gap_s'] = link['gap_ns']/NS
            data[direction+'_before_id'] = link['before']['id']
            data[direction+'_before_tcp_g'] = link['before']['rx_ns']/NS
            for label in ('first_after','after','fresh'):
                frame = link[label]
                prefix = direction+'_'+label+'_'
                data.update({prefix+k:frame[k] for k in ('id','flow')})
                if label!='first_after':
                    data[prefix+'bssid'] = link[label+'_segment']['bssid']
                data[prefix+'admit_g'] = frame['capture_ns']/NS
                data[prefix+'tcp_g'] = frame['rx_ns']/NS
                data[prefix+'tcp_elapsed_s'] = (frame['rx_ns']-at)/NS
                data[prefix+'release_elapsed_s'] = (frame['release_sim_ns']-at)/NS
        for label in ('first_after','after','fresh'):
            data[label+'_both_tcp_s'] = max(data[d+'_'+label+'_tcp_elapsed_s'] for d in ('up','down'))
        yield data


def completed(task, slot, event, motion, *, review=False):
    row,audit,ready,evidence = audited(task,slot,event,review=review)
    if not audit:
        if row.get('error')=='Network gateway receipt stale':
            # Local /net01/gateway_state watchdog, not a business-data age.
            result = read(task/slot['case']/'result.json')
            row.update(interruption_kind='host_gateway_receipt_timeout',
                       interrupted_window_s=result['sim_elapsed'])
        return row,None
    manual = ready['tb_comm']
    if (ready.get('map_delay_ns') is not None or 'map_delay' in evidence
            or any(manual[k] for k in ('delay_s','jitter_amplitude_s','loss_probability'))):
        raise ValueError(f'{task}: unexpected manual treatment')
    case = task/slot['case']
    end = audit['actual_window']['end']
    car = tracks(case,audit)
    dual = slot['arm'] in DUAL
    radio = network(case,end,dual,evidence)
    if dual:
        radio.pop('burst_interval_receipts')
    # Keep the audit's model-sample estimate distinct from clipped trajectory distances.
    row['audit_motion_m'] = row.pop('motion_m')
    def segment(label,start,stop,robots=ROBOTS):
        rows = [dict(task=task.name,block=slot['block'],arm=slot['arm'],window=label,
                     **car(robot,start,stop)) for robot in robots]
        if dual:
            for r in rows:
                r['audit_basis'] = row.get('review','original')
        motion.extend(rows)
        return rows
    row.update(end_g=end,first_sent_xy=first_sent_xy(audit),
               manual_delay_s=manual['delay_s'],manual_loss=manual['loss_probability'],
               **radio,**team(segment('full',START,end)))
    if not dual:
        segment('burst_interval',*BURST)
    elif slot['arm']=='roam':
        for robot,ev in evidence['roam']['robots'].items():
            if ev['reassoc_ns']<ev['stable_reassoc_ns']:
                segment('first_to_last_assoc',ev['reassoc_ns']/NS,ev['stable_reassoc_ns']/NS,[robot])
    def common(label,stop):
        stats = radio if stop==end else network(case,stop,dual)
        return dict(**team(segment(label,START,stop)),**stats)
    return row,(ready,common,segment,evidence.get('roam'))


def compare(base, treatment, traces):
    arm = treatment['arm']
    row = dict(block=base['block'],arm=arm,control=base['task'],treatment=treatment['task'],
               control_status=base['outcome'],treatment_status=treatment['outcome'],
               qualified=base['outcome'] in VALID and treatment['outcome'] in VALID)
    if not row['qualified']:
        return row
    a,b = traces[base['task']],traces[treatment['task']]
    if (base['case']!=treatment['case'] or any(a[0][k]!=b[0][k] for k in (
            'common_start_xy_yaw','world_sha256','fixed_seeds','exp05_maps','tb_comm'))):
        raise ValueError(f"Unmatched pair {row['block']} {arm}")
    end = min(base['end_g'],treatment['end_g'])
    row.update(common_end_g=end,common_s=end-START,first_sent_same=base['first_sent_xy']==treatment['first_sent_xy'])
    for key in ('T95_s','T98_s','restricted_s'):
        if base[key] is not None and treatment[key] is not None:
            row['delta_'+key] = round(treatment[key]-base[key],6)
    label = f"{base['task']}-{treatment['task']}"
    control,trial = a[1](label,end),b[1](label,end)
    for k in ('distance_m','stationary_fraction','longest_stationary_s','active_stationary_s',
              'no_goal_stationary_s','requests','accepted','stall_canceled','stale_commands',
              'moving_stale_samples','p95_s','jitter_s','team_gap_s','worst_car_gap_s',
              'mac_retries','mac_retry_fraction','mac_drops','tcp_retx'):
        row['control_'+k],row['treatment_'+k] = control[k],trial[k]
        row['delta_'+k] = trial[k]-control[k]
    if arm=='roam':
        row['control_audit'] = base.get('review','original')
        row['treatment_audit'] = treatment.get('review','original')
        for robot,handover in b[3]['robots'].items():
            start = handover['switch_ns']/NS
            stop = min(end,max(handover[d]['after']['rx_ns'] for d in ('up','down'))/NS)
            first = min(end,max(handover[d]['first_after']['rx_ns'] for d in ('up','down'))/NS)
            if start<stop:
                for trace in (a,b):
                    trace[2]('handover_'+label,start,stop,[robot])
                    if first<stop:
                        trace[2]('first_tcp_'+label,start,first,[robot])
    return row


def summarize(schedule,output):
    with schedule.open() as stream:
        slots = list(csv.DictReader(stream))
    with schedule.with_name('execution.jsonl').open() as stream:
        events = {e['task']:e for e in map(json.loads,stream)}
    arms = DUAL if slots[0]['arm'] in DUAL else SINGLE
    attempts,groups,motion,traces,links = [],defaultdict(list),[],{},[]
    reviews = {}
    for slot in slots:
        for k in ('position','session','physics_seed'):
            slot[k] = int(slot[k])
        task = schedule.parent.parent/slot['task']
        event = events.get(task.name,{})
        row,traces[task.name] = completed(task,slot,event,motion)
        attempts.append(row)
        groups[slot['block']].append(row)
        if arms==DUAL and (task/'comm-review'/f"{slot['case']}.json").is_file():
            reviewed,traces[task.name] = completed(task,slot,event,motion,review=True)
            reviewed['original_outcome'] = row['outcome']
            reviews[task.name] = reviewed
        if arms==DUAL and traces[task.name]:
            links.extend(handovers(reviews.get(task.name,row),traces[task.name][3]))
    size = len(arms)
    cohorts = {'pairs.csv':[g[:size] for g in groups.values()]}
    if any(len(g)>size for g in groups.values()):
        cohorts['pairs-retest.csv'] = [with_retests(g,size,'arm') for g in groups.values()]
    output.mkdir(parents=True,exist_ok=True)
    if reviews:
        write(output/'reviews.csv',list(reviews.values()))
        eligible = {name:r for name,r in reviews.items() if r['outcome'] in VALID}
        for name,batches in list(cohorts.items()):
            if any(r['task'] in eligible for batch in batches for r in batch):
                cohorts[name.replace('.csv','-reviewed.csv')] = [
                    [eligible.get(r['task'],r) for r in batch] for batch in batches]
    compared = {}
    for name,batches in cohorts.items():
        pairs = []
        for batch in batches:
            by_arm = {r['arm']:r for r in batch}
            for arm in arms[1:]:
                base,trial = by_arm[arms[0]],by_arm[arm]
                key = base['task'],trial['task'],base.get('review'),trial.get('review')
                if key not in compared:
                    compared[key] = compare(base,trial,traces)
                pairs.append(compared[key])
        write(output/name,pairs)
        for arm in arms[1:]:
            delta = [r['delta_restricted_s'] for r in pairs if r['arm']==arm and r['qualified']]
            if delta:
                print(name,arm,len(delta),'pairs',f'mean={fmean(delta):+.3f} s median={median(delta):+.3f} s')
    write(output/'attempts.csv',attempts)
    write(output/'motion.csv',motion)
    if links:
        write(output/'handover.csv',links)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('schedule',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    summarize(args.schedule,args.output)
