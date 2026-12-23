"""Offline Waffle communication metrics for a closed case, in simulation seconds.

Unprefixed durations of robot states are sums over the three robots. No-goal
time consists of pre-first-request, pending and other idle time (including
the final idle tail). Use the local permission UUID, never the reply time,
to mark the beginning and end of an accepted goal. Neither implies motion.
Physical state and trajectory overlap are observer-only diagnostics.
"""
from collections import Counter
import csv
import json
from math import floor
from pathlib import Path
from statistics import fmean, median


ROBOTS = ('tb1','tb2','tb3')
NS = 1_000_000_000


def distribution(row, key, samples):
    row[key+'_n'] = len(samples)
    row[key+'_mean_s'] = fmean(samples) if samples else None
    row[key+'_median_s'] = median(samples) if samples else None
    row[key+'_max_s'] = max(samples) if samples else None


def goal_times(actions, events, start, end):
    """One robot. Count a pending request only until local acceptance,
    revocation, explicit rejection or the end of observation.
    """
    accepted = {e['uuid']:e['sim_ns']/NS for e in events if e['kind']=='accepted'}
    revoked = {e['uuid']:e['sim_ns']/NS for e in events if e['kind']=='revoked'}
    active = sum(min(end,revoked[uid])-t for uid,t in accepted.items() if t <= end)
    requests = {uid:a for uid,a in actions.items() if start <= a['request_g'] <= end}
    first = min((a['request_g'] for a in requests.values()),default=end)
    pending, local, replies = 0., [], []
    for uid,action in requests.items():
        sent = action['request_g']
        received = action.get('response_g')
        if action.get('accepted') and received is not None and received <= end:
            replies.append(received-sent)
        if uid in accepted and accepted[uid] <= end:
            local.append(accepted[uid]-sent)
            pending += local[-1]
        else:
            until = min(revoked.get(uid,end),end)
            if received is not None and action['accepted'] is False:
                until = min(until,received)
            pending += until-sent
    no_goal = end-start-active
    return (dict(requests=len(requests), no_goal_s=no_goal, pre_request_s=first-start,
                 pending_s=pending, idle_s=no_goal-(first-start)-pending),local,replies)


def headquarters(path, start, end):
    """Age at consumption. A missing route is not proof of expiry. A guard
    observation with no idle robot blocked is not a deferred dispatch.
    """
    ages = dict(map_age=[],pose_age=[],route_age=[])
    counts = Counter()
    with path.open() as stream:
        for line in stream:
            if not line.startswith(('{"kind": "traditional_real_decision"', '{"kind": "hq_',
                                    '{"kind": "active_route_guard_snapshot"')):
                continue
            event = json.loads(line)
            kind = event['kind']
            if kind=='hq_safety_applied':
                map_limit = event['map_age_limit_s']
                continue
            if not start <= event['sim'] <= end:
                continue
            if kind=='traditional_real_decision':
                obs = event['observed_state_and_candidates']
                t = obs['sim_stamp']
                ages['map_age'].append(t-obs['map']['stamp'])
                ages['pose_age'].extend(t-r['pose_stamp'] for r in obs['robots']
                                        if r['pose_stamp'] is not None)
            elif kind=='active_route_guard_snapshot':
                ages['route_age'].extend((event['snapshot_sim_ns']-p['plan_sim_ns'])/NS
                                         for p in event['plans'].values())
            elif kind=='hq_dispatch_deferred':
                counts['guard_checks_flagged'] += 1
                blocked = event['blocked_robots']
                if blocked:
                    stale = event['stale_maps']
                    counts['deferred_decisions'] += 1
                    counts['blocked_robot_slots'] += len(blocked)
                    # Reasons may co-occur. Only count a positive expiry witness.
                    counts['expired_map_decisions'] += any(
                        stamp is not None and event['sim']-stamp > map_limit
                        and (topic=='/merge_map' or topic.split('/')[1] in blocked)
                        for topic,stamp in stale.items())
                    counts['missing_map_decisions'] += any(v is None for v in stale.values())
                    counts['missing_route_decisions'] += bool(event['missing_routes'])
                    counts['cancelling_decisions'] += bool(event['cancelling'])
            elif kind in ('hq_cancel_response','hq_cancel_fault'):
                counts[kind] += 1
    row = {k:counts[k] for k in ('guard_checks_flagged','deferred_decisions','blocked_robot_slots',
                                 'expired_map_decisions','missing_map_decisions','missing_route_decisions',
                                 'cancelling_decisions','hq_cancel_response','hq_cancel_fault')}
    for key,samples in ages.items():
        distribution(row,key,samples)
    return row


def trajectories(path, start, end, faults):
    """Left-sample stationary estimate using run_case.stop_motion thresholds.
    Skip intervals over the observer's 0.30 s model-gap limit. Count distinct
    robots per world-aligned 0.25 m cell, not repeated sensor coverage.
    """
    previous = {}
    observed, still, protected = Counter(), Counter(), Counter()
    cells = {r:set() for r in ROBOTS}
    with path.open() as stream:
        for sample in csv.DictReader(stream):
            name,t = sample['robot'],float(sample['sim_s'])
            if start <= t <= end:
                cells[name].add((floor(4*float(sample['x'])),floor(4*float(sample['y']))))
            if name in previous:
                last,stationary = previous[name]
                lo,hi = max(start,last),min(end,t)
                if lo < hi and t-last <= .30+1e-9:
                    observed[name] += hi-lo
                    if stationary:
                        still[name] += hi-lo
                        if name in faults:
                            protected[name] += max(0.,hi-max(lo,faults[name]))
            previous[name] = t, (float(sample['speed_xy']) < .01 and abs(float(sample['angular_z'])) < .03)
    row = {}
    for robot in ROBOTS:
        row[robot+'_stationary_s'] = still[robot] if observed[robot] else None
    if all(observed[r] for r in ROBOTS):
        visits = Counter(cell for points in cells.values() for cell in points)
        row.update(trajectory_observed_s=sum(observed.values()),stationary_s=sum(still.values()),
                   stationary_after_fault_s=sum(protected.values()),
                   trajectory_cells=len(visits),shared_trajectory_cells=sum(n>1 for n in visits.values()))
        if visits and all(cells.values()):
            row['trajectory_overlap'] = row['shared_trajectory_cells']/len(visits)
    return row


def measure(case, *, qualified=True):
    """Return a flat row. Caller supplies the separate communication audit
    qualification. Failed attempts retain fault and stop evidence only.
    """
    case = Path(case)
    audit_path = case.parent/'audit'/f'{case.name}.json'
    result_path = case/'result.json'
    result = json.loads(result_path.read_bytes()) if result_path.exists() else {}
    audit = json.loads(audit_path.read_bytes()) if audit_path.exists() else {}
    valid = bool(qualified and audit and audit['observed_window_qualified']
                 and not audit['positive_contact'] and audit['contact']['ros_qualified']
                 and audit['contact']['native_qualified'])
    row = dict(metrics_qualified=valid, observed_stop=result.get('observed_stop'),
               end_reason=result.get('end_reason'),autonomy_started=result.get('smoke_started'),
               requests_closed=result.get('final_request_ownership',{}).get('closed'),
               lifecycle_pause_healthy=result.get('lifecycle_pause_healthy'),
               hazard=result.get('hazard'),run_error=result.get('error'),stop_error=result.get('stop_error'))
    if audit:
        ports = {r:data['ports'] for r,data in audit['gateway']['robots'].items()}
        start,end = (audit['actual_window'][k] for k in ('start','end'))
    else:
        # Without closure/copy evidence retain the host result only.
        if not (case.parent/'post-exit'/case.name/'proof.json').is_file():
            return row
        ports_path = case/'robot-ports.json'
        if not ports_path.exists():
            return row
        ports = json.loads(ports_path.read_bytes())['robots']
        start = result.get('autonomy_start_sim')
        elapsed = result.get('sim_elapsed')
        if start is None or elapsed is None:
            return row
        end = start+elapsed
    faults = {}
    for robot in ROBOTS:
        port = ports.get(robot)
        if not port or not port.get('motion'):
            if valid:
                raise ValueError(f'{case.name}: missing motion evidence for {robot}')
            return row
        for e in port['motion']['events']:
            if e['kind']=='halt' and e['reason'] and e['sim_ns'] is not None and start <= e['sim_ns']/NS <= end:
                faults[robot] = e['sim_ns']/NS
                row[robot+'_fault'] = e['reason']
                row[robot+'_fault_g'] = faults[robot]
    row['protection_halts'] = len(faults)
    tracks = case/'trajectories.csv'
    if not valid:
        if faults and tracks.exists():
            evidence = trajectories(tracks,start,end,faults)
            row['stationary_after_fault_s'] = evidence.get('stationary_after_fault_s')
        return row
    row.update(window_s=end-start, keep=audit['totals'].get('keep',0), wait=audit['totals'].get('wait',0),
               selected_without_request=sum(c is None for d in audit['decisions'] for c in d['dispatch']))
    local, replies = [], []
    for robot in ROBOTS:
        actions = {uid:a for uid,a in audit['actions'].items() if a['robot']==robot}
        part,accepted,ack = goal_times(actions,ports[robot]['motion']['events'],start,end)
        part['motion_m'] = audit['robots'][robot]['motion_m']
        local.extend(accepted)
        replies.extend(ack)
        for key,value in part.items():
            row[robot+'_'+key] = value
            row[key] = row.get(key,0)+value
    distribution(row,'local_accept',local)
    distribution(row,'accept_reply',replies)
    row.update(headquarters(case/'controller/allocation-events.jsonl',start,end))
    row.update(trajectories(tracks,start,end,faults))
    return row
