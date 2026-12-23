"""Summarize closed tbcom21 orders while the serial executor is stopped.

All times are simulation seconds. A paired delta is arm minus the same block's
control (d0 for delay, d3 for jitter/loss). Valid non-hits remain in the
denominators. Time differences require two observed hits. Arm means weight
orders equally, including the mean of within-order delay standard deviations.
Application omission rates pool eligible map and plan frames separately.
Unprefixed comparisons always use the original plan. The with_supplement_
columns show the sensitivity analysis with a separate w1 d3 control.
"""
import argparse
import csv
import fcntl
import json
from pathlib import Path
from statistics import fmean
import sys

from .metrics import measure
from .wire import ARMS, profile


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/'local-runs/tbcom21'
ID = ('position','phase','task','case','block','arm','session')
SEEDS = ('physics_seed','network_seed','native_rng_run')
VALID = ('reached','not_reached_within_budget')
TIMES = ('T95_s','T98_s')
STATES = ('no_goal','pre_request','pending','idle','stationary','stationary_after_fault')
COUNTS = ('in_window','cross_end','requests','local_accept_n','accept_reply_n',
          'keep','wait','selected_without_request','deferred_decisions','blocked_robot_slots',
          'expired_map_decisions','missing_map_decisions','missing_route_decisions',
          'cancelling_decisions','mask_ticks_over_600ms','readiness_polls_over_500ms',
          'guard_receipts_over_600ms','observer_receipt_over_600ms','projected_odom_over_500ms',
          'bridge_source_over_700_or_850ms')
COMPARE = (*TIMES,'local_accept_median_s','accept_reply_median_s','map_age_mean_s',
           'pose_age_mean_s','route_age_mean_s','deferred_decisions','keep','wait',
           'motion_m','trajectory_overlap',*(s+'_fraction' for s in STATES))


def communication(proof, end):
    """Both capture and release before autonomy end. Threshold witnesses
    have different units (ticks, polls, messages) and must not be added.
    """
    e, limits = proof['evidence'],proof['limits']
    delay = e['delay_s']
    masks = limits['robot_mask_age'].values()
    ready = limits['action_readiness_polls_over_500ms']
    receipts = limits['armed_guard_receipt_over_600ms'].values()
    hi = round(end*1e9)
    row = dict(in_window=e['in_window'],cross_end=e['cross_end'],
               delay_mean_s=delay['mean'],delay_sd_s=delay['stdev'],delay_p95_s=delay['p95'],
               mask_age_max_s=max(r['max_ns'] for r in masks)/1e9,
               mask_ticks_over_600ms=sum(r['over_600ms_ticks'] for r in masks),
               readiness_polls_over_500ms=sum(20e9 <= r['business_time'] < hi for r in ready),
               guard_receipts_over_600ms=sum(20e9 <= r['sim_ns'] < hi for rows in receipts for r in rows),
               observer_receipt_over_600ms=limits['observer_receipt_over_600ms'],
               projected_odom_over_500ms=limits['projected_odom_over_500ms'],
               bridge_source_over_700_or_850ms=sum(limits['bridge_source_over_700_or_850ms'].values()))
    for topic,loss in e['loss'].items():
        row[topic+'_eligible'] = n = loss['eligible']
        row[topic+'_dropped'] = loss['dropped']
        row[topic+'_loss_rate'] = loss['dropped']/n if n else None
    return row


def classify(audit, details):
    # Do not treat routine T98 shutdown as protection. Keep the original
    # fault text even when no independent audit could be produced.
    error = details.get('run_error') or ''
    hazard = details.get('hazard') or ''
    # A post-failure seal error is not evidence that a safety limit fired.
    if (details.get('protection_halts') or audit.get('positive_contact')
            or hazard and not hazard.startswith('Controlled-time seal failed:')
            or ' motion stopped: ' in error
            or error.startswith(('peer state heartbeat stale','peer odom/source-time TF not fresh',
                                 'Network guardian INVALID','STA1 INVALID','STA2 INVALID','STA3 INVALID'))):
        return 'protection'
    coverage = audit.get('coverage',{})
    if coverage.get('status')=='missing_data':
        return 'missing_data'
    if details['metrics_qualified'] and coverage['quality_valid_samples']>0:
        if coverage['status']=='reached' and coverage['T98_s'] is not None:
            return 'reached'
        if (coverage['status']=='not_reached_within_budget' and coverage['T98_s'] is None
                and audit['full_window'] and audit['end_reason']=='simulation_budget'):
            return 'not_reached_within_budget'
    return 'engineering_error'


def attempt(slot, event, control):
    task = ROOT/'local-runs'/slot['task']
    name = slot['case']
    original,proof = (task/folder/f'{name}.json' for folder in ('audit','comm-audit'))
    audit = json.loads(original.read_bytes()) if original.exists() else {}
    comm = json.loads(proof.read_bytes()) if proof.exists() else {}
    expected = profile(slot['arm'],slot['physics_seed'])
    if (any(r[k]!=slot[k] for r in (audit,comm) if r for k in ('case','session'))
            or audit and (audit['map']!=slot['map'] or audit['fixed_seeds']!={k:slot[k] for k in SEEDS})
            or comm and comm['tb_comm']!=expected):
        raise ValueError(f'{task.name}: mismatched evidence')
    verified = event['state']=='AUDITED' and comm.get('state')=='VERIFIED'
    details = measure(task/name,qualified=verified)
    status = classify(audit,details)
    valid = status in VALID
    coverage = audit.get('coverage',{})
    row = {k:slot[k] for k in (*ID,'map',*SEEDS)}
    row.update(control=control,nominal_s=expected['delay_s'],amplitude_s=expected['jitter_amplitude_s'],
               omission_probability=expected['loss_probability'],outcome=status,qualified=valid,
               execution_state=event['state'],comm_state=comm.get('state'),
               coverage_status=coverage.get('status'),
               error=comm.get('error') or event.get('error'),
               exit_failure=' | '.join(f"{f['label']} {f['signal'] or f['exit_code']} launch.log#{f['line']}"
                                       for f in audit.get('launch_child_failures',[])))
    for k in TIMES:
        row[k] = coverage.get(k) if valid else None
        row['excluded_'+k] = None if valid else coverage.get(k)
    row.update(details)
    if audit:
        row.update(end_reason=audit['end_reason'],decisions=audit['totals']['decisions'],
                   positive_contact=audit['positive_contact'],
                   ros_qualified=audit['contact']['ros_qualified'],native_qualified=audit['contact']['native_qualified'])
    if valid:
        row.update(communication(comm,audit['actual_window']['end']))
        row['robot_s'] = 3*row['window_s']
        for key in STATES:
            if row.get(key+'_s') is not None:
                row[key+'_fraction'] = row[key+'_s']/row['robot_s']
    for path,key in ((original,'audit'),(proof,'comm_audit'),(task/name/'result.json','result')):
        row[key] = path.relative_to(ROOT).as_posix() if path.exists() else None
    return row


def compare(row, control, prefix=''):
    matched = row['qualified'] and control.get('qualified',False)
    row[prefix+'control_task'] = control.get('task')
    row[prefix+'control_outcome'] = control.get('outcome')
    row[prefix+'pair_qualified'] = matched
    for key in COMPARE:
        base,value = control.get(key),row.get(key)
        if key in TIMES:
            row[prefix+'control_'+key] = base
        row[prefix+'delta_'+key] = value-base if matched and value is not None and base is not None else None


def paired(rows):
    by_arm = {(r['block'],r['arm']):r for r in rows if r['phase']!='supplemental'}
    extra = {(r['block'],r['arm']):r for r in rows if r['phase']=='supplemental'}
    for row in rows:
        key = row['block'],row['control']
        primary = by_arm.get(key,{})
        compare(row,primary)
        if row['phase'] in ('jitter','loss') and extra:
            use_extra = not primary.get('qualified') and extra.get(key,{}).get('qualified')
            row['with_supplement_control_source'] = 'supplemental' if use_extra else 'original'
            compare(row,extra[key] if use_extra else primary,'with_supplement_')
    return rows


def completed():
    plan = json.loads((STUDY/'plan.json').read_bytes())
    slots = plan['slots']
    for block in plan['blocks']:
        group = [s for s in slots if s['block']==block]
        if (sorted(s['arm'] for s in group)!=sorted(ARMS)
                or any(s[k]!=group[0][k] for s in group for k in
                       ('case','map','world_sha256','starts','decision_period_s',*SEEDS))):
            raise ValueError(f'{block}: unpaired study plan')
    with (STUDY/'serial.lock').open() as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Wait for the current serial interval to finish.')
        events = (STUDY/'execution.jsonl').read_text().splitlines()
        last = {e['position']:e for e in map(json.loads,events)}
        rows = []
        for pos,event in sorted(last.items()):
            slot = slots[pos-1]
            if any(event[k]!=slot[k] for k in ID):
                raise ValueError(f'Position {pos} differs from plan')
            if event['state'] in ('AUDITED','REVIEW'):
                rows.append(attempt(slot,event,plan['controls'].get(slot['arm'])))
        journal = STUDY/'supplemental-execution.jsonl'
        if journal.exists():
            event = json.loads(journal.read_text().splitlines()[-1])
            slot = json.loads((STUDY/'supplemental.json').read_bytes())['slot']
            if (slot!=dict(slots[2],position=103,task='tbc21s03',session=2026270103,phase='supplemental')
                    or any(event[k]!=slot[k] for k in ID)):
                raise ValueError('Supplemental control differs from plan')
            if event['state'] in ('AUDITED','REVIEW'):
                rows.insert(24,attempt(slot,event,None))
    return paired(rows)


def summary(rows):
    for arm in ARMS:
        group = [r for r in rows if r['arm']==arm and r['phase']!='supplemental']
        if not group:
            continue
        valid = [r for r in group if r['qualified']]
        out = dict(phase=group[0]['phase'],arm=arm,control=group[0]['control'],
                   completed=len(group),qualified=len(valid))
        for status in (*VALID,'missing_data','protection','engineering_error'):
            out[status] = sum(r['outcome']==status for r in group)
        for key in ('protection_halts','stationary_after_fault_s'):
            observed = [r[key] for r in group if r.get(key) is not None]
            out['observed_'+key] = len(observed)
            out['total_'+key] = sum(observed) if observed else None
        prefixes = ('','with_supplement_') if 'with_supplement_pair_qualified' in group[0] else ('',)
        for prefix in prefixes:
            matches = [r for r in group if r[prefix+'pair_qualified']]
            out[prefix+'n_pairs'] = len(matches)
            out[prefix+'paired_hits'] = sum(r['T98_s'] is not None for r in matches)
            out[prefix+'paired_control_hits'] = sum(r[prefix+'control_T98_s'] is not None for r in matches)
            for key in COMPARE:
                values = [r[prefix+'delta_'+key] for r in matches if r[prefix+'delta_'+key] is not None]
                out[prefix+'n_delta_'+key] = len(values)
                out[prefix+'mean_delta_'+key] = fmean(values) if values else None
        for topic in ('maps','plans'):
            n = sum(r[topic+'_eligible'] for r in valid)
            lost = sum(r[topic+'_dropped'] for r in valid)
            out[topic+'_eligible'] = n if valid else None
            out[topic+'_dropped'] = lost if valid else None
            out[topic+'_loss_rate'] = lost/n if n else None
        for key in COUNTS:
            out['total_'+key] = sum(r[key] for r in valid) if valid else None
        for key in ('delay_mean_s','delay_sd_s','delay_p95_s','mask_age_max_s','window_s',
                    *(s+'_s' for s in STATES),*COMPARE):
            values = [r[key] for r in valid if r.get(key) is not None]
            out['n_'+key] = len(values)
            out['mean_'+key] = fmean(values) if values else None
        yield out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary',action='store_true',help='One row per treatment')
    parser.add_argument('--output',type=Path,help='Create one CSV. Default is stdout.')
    args = parser.parse_args()
    rows = completed()
    if not rows:
        parser.error('No closed orders')
    if args.summary:
        rows = list(summary(rows))
    keys = dict.fromkeys(k for row in rows for k in row)
    stream = sys.stdout
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        stream = args.output.open('x',newline='')
    writer = csv.DictWriter(stream,fieldnames=list(keys),lineterminator='\n')
    writer.writeheader()
    for row in rows:
        writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})
    if args.output:
        stream.close()


if __name__=='__main__':
    main()
