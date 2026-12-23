"""Summarize closed tbdelay20 orders. Times start at G20. Deltas are dose minus zero.

The accepted-goal median uses audit.actions (response_g - request_g), including
system processing. MR3 means cover capture to release. Shared maps count robot
relay receipts. Outcome describes T98. A valid non-hit may still have T95.
Excluded times are diagnostic only. Paired counts include valid non-hits,
while deltas require both values. Each order has equal weight in a mean.
"""
import argparse
import csv
import fcntl
import json
from pathlib import Path
from statistics import fmean, median
import sys


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/'local-runs/tbdelay20'
DELAYS = (0,100,200,300,400,500)
SEEDS = ('physics_seed','network_seed','native_rng_run')
IDENTITY = ('position','task','case','block','session','delay_ms')
VALID = ('reached','not_reached_within_budget')
TIMES = ('T95_s','T98_s')
PAIRED = (*TIMES,'goal_accept_median_sim_ms')
LINK = ('uplink_wall_ms','uplink_sim_ms','downlink_wall_ms','downlink_sim_ms')


def completed():
    plan = json.loads((STUDY/'plan.json').read_text())
    slots = plan['slots']
    if (len(slots) != 24 or {s['block'] for s in slots} != {'w1','w2','x1','x2'}
            or len({s['session'] for s in slots}) != 24 or len({s['task'] for s in slots}) != 24):
        raise ValueError('Expected 24 distinct tbdelay20 orders')
    for block in {s['block'] for s in slots}:
        group = [s for s in slots if s['block'] == block]
        if (sorted(s['delay_ms'] for s in group) != list(DELAYS)
                or any(s[k] != group[0][k] for s in group for k in
                       ('case','map','starts','world_sha256',*SEEDS))
                or any(s['decision_period_s'] != 5 for s in group)):
            raise ValueError(f'{block}: unmatched geometry, seeds, cadence or doses')
    # Snapshot only the study journal between serial invocations. Never open
    # an order's files on PLAN/RUN_STARTED or even on RUN_EXITED alone.
    with (STUDY/'serial.lock').open() as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Wait for the current tbdelay20 serial interval to finish.')
        events = (STUDY/'execution.jsonl').read_text().splitlines()
    last = {e['position']:e for e in map(json.loads,events)}
    for position,event in sorted(last.items()):
        if event['state'] not in ('AUDITED','REVIEW'):
            continue
        slot = slots[position-1]
        if any(event[k] != slot[k] for k in IDENTITY):
            raise ValueError(f'{position}: journal differs from plan')
        yield slot,event


def outcome(event, progress, original, delay):
    coverage = original.get('coverage',{})
    if coverage.get('status') == 'missing_data':
        return 'missing_data'
    if event['state'] == 'REVIEW' or delay.get('state') == 'FAILED':
        return 'engineering_error'
    if not (progress.get('state') == 'AUDITED' and delay.get('state') == 'VERIFIED'
            and original.get('observed_window_qualified') is True
            and progress['observed_window_qualified'] is True and original['positive_contact'] is False
            and all(original['contact'][k] is True for k in ('ros_qualified','native_qualified'))
            and coverage['quality_valid_samples'] > 0):
        return 'unknown'
    if coverage['status'] == 'reached' and coverage['T98_s'] is not None:
        return 'reached'
    if (coverage['status'] == 'not_reached_within_budget' and coverage['T98_s'] is None
            and original['full_window'] and original['end_reason'] == 'simulation_budget'):
        return 'not_reached_within_budget'
    return 'unknown'


def attempt(slot, event):
    name, ms = slot['case'], slot['delay_ms']
    task = ROOT/'local-runs'/slot['task']
    progress = task/'progress.jsonl'
    audit = task/'audit'/f'{name}.json'
    proof = task/'delay-audit'/f'{name}.json'
    p = json.loads(progress.read_text()) if progress.exists() else {}
    a = json.loads(audit.read_text()) if audit.exists() else {}
    d = json.loads(proof.read_text()) if proof.exists() else {}
    if (any(r['session'] != slot['session'] for r in (p,a,d) if r)
            or any(r['case'] != name for r in (a,d) if r)
            or p and (p['identity'] != name or p['audit'] != str(audit.relative_to(ROOT)))
            or a and (a['map'] != slot['map'] or a['fixed_seeds'] != {k:slot[k] for k in SEEDS})
            or d and d['mr3_delay'] != dict(base='D0',one_way_wall_ms=ms,supervision_flows=[89,95])):
        raise ValueError(f'{task.name}: evidence belongs to another order')
    coverage = a.get('coverage',{})
    if a and p and any(p[k] != coverage[k] for k in ('status',*TIMES)):
        raise ValueError(f'{task.name}: progress differs from the original audit')
    row = {k:slot[k] for k in (*IDENTITY,'map',*SEEDS)}
    row.update(outcome=outcome(event,p,a,d),execution_state=event['state'],
               coverage_status=coverage.get('status'),end_reason=a.get('end_reason'),
               delay_state=d.get('state'),error=d.get('error') or event.get('error'))
    row['exit_failure'] = ' | '.join(
        f"{f['label']} {f['signal'] or f['exit_code']} at launch.log#{f['line']}"
        for f in a.get('launch_child_failures',[]))
    valid = row['outcome'] in VALID
    for key in TIMES:
        row[key] = coverage.get(key) if valid else None
        row['excluded_'+key] = None if valid else coverage.get(key)
    row['T95_outcome'] = row['outcome']
    if valid:
        row['T95_outcome'] = ('reached' if row['T95_s'] is not None else
                              'not_reached_within_budget' if a['full_window'] else 'unknown')
    row.update({k:None for k in ('frames',*LINK,'goal_accept_median_sim_ms','requested','accepted',
                                'motion_m','plans_received','shared_maps_relayed',
                                'ros_qualified','native_qualified','positive_contact')})
    if d.get('state') == 'VERIFIED':
        ev = d['evidence']
        if ev['nominal_ms'] != ms:
            raise ValueError(f'{task.name}: dose differs from verification')
        row['frames'] = ev['frames']
        for key in LINK:
            direction,clock = key.split('_',1)
            sample = ev['groups'][direction][clock]
            row[key] = sample['mean'] if sample else None
    if a:
        actions = a['actions'].values()
        accepted = [g for g in actions if g.get('accepted') is True]
        elapsed = [(g['response_g']-g['request_g'])*1000 for g in accepted
                   if g.get('response_g') is not None and g.get('request_g') is not None
                   and g['response_g'] >= g['request_g']]
        row.update(requested=len(actions),accepted=len(accepted),
                   goal_accept_median_sim_ms=median(elapsed) if elapsed else None,
                   motion_m=sum(r['motion_m'] for r in a['robots'].values()),
                   positive_contact=a['positive_contact'])
        for k in ('plans_received','shared_maps_relayed'):
            row[k] = sum(r[k] for r in a['gateway']['robots'].values())
        for k in ('ros_qualified','native_qualified'):
            row[k] = a['contact'][k]
    for path,key in ((progress,'progress'),(audit,'audit'),(proof,'delay_audit')):
        row[key] = path.relative_to(ROOT).as_posix() if path.exists() else None
    return row


def paired(rows):
    zeros = {r['block']:r for r in rows if r['delay_ms'] == 0}
    for row in rows:
        zero = zeros.get(row['block'],{})
        row.update(zero_task=zero.get('task'),zero_outcome=zero.get('outcome'))
        zero_valid = zero.get('outcome') in VALID
        row['pair_qualified'] = row['delay_ms'] != 0 and row['outcome'] in VALID and zero_valid
        for key in PAIRED:
            row['zero_'+key] = zero[key] if zero_valid else None
            comparable = row['pair_qualified'] and row[key] is not None and zero[key] is not None
            row['delta_'+key] = row[key]-zero[key] if comparable else None
    return rows


def summary(rows):
    for ms in DELAYS:
        group = [r for r in rows if r['delay_ms'] == ms]
        result = dict(delay_ms=ms,completed=len(group))
        for state in (*VALID,'missing_data','engineering_error','unknown'):
            result[state] = sum(r['outcome'] == state for r in group)
        pairs = [r for r in group if r['pair_qualified']]
        result.update(n_pairs=len(pairs),paired_T98_hits=sum(r['outcome']=='reached' for r in pairs),
                      paired_zero_T98_hits=sum(r['zero_outcome']=='reached' for r in pairs))
        for key in (*PAIRED,*('delta_'+k for k in PAIRED),*LINK,
                    'requested','accepted','motion_m','plans_received','shared_maps_relayed'):
            values = [r[key] for r in group if r['outcome'] in VALID and r[key] is not None]
            result['n_'+key] = len(values)
            result['mean_'+key] = fmean(values) if values else None
        yield result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary',action='store_true',help='Write equal-weight means by delay')
    parser.add_argument('--output',type=Path,help='Create one CSV. Default is stdout.')
    args = parser.parse_args()
    rows = paired([attempt(slot,event) for slot,event in completed()])
    if not rows:
        parser.error('No completed positions')
    if args.summary:
        rows = list(summary(rows))
    stream = sys.stdout
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        stream = args.output.open('x',newline='')
    writer = csv.DictWriter(stream,fieldnames=rows[0].keys(),lineterminator='\n')
    writer.writeheader()
    for row in rows:
        writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})
    if args.output:
        stream.close()


if __name__ == '__main__':
    main()
