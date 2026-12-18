"""Record S02 pilot failures and collect diagnostics in unused slots.

The original REVIEW_REQUIRED and the formal gate remain in force. This driver
cannot replace a consumed physical attempt or start exploration. A reviewed
pre-autonomy failure may use the original single-successor rule. Each dispatch
requires the next exact identity.
"""
import argparse
import fcntl
import sys
from unittest.mock import patch

from tools.exp08 import fixed
from tools.exp08.fixed import ROOT, TASK_NAME, SESSION_BASE, base, read, run


TASK = ROOT/'local-runs'/TASK_NAME
REVIEW = TASK/'fixed-reviews.jsonl'


def budget_review(slot):
    name = slot['identity']
    a = read(TASK/'audit'/f'{name}.json')
    proof = read(TASK/'post-exit'/name/'proof.json')
    original = read(TASK/name/'result.json')
    history = base.states(TASK,name)
    final = a['visits'][-1]
    g9, = [goal for goal in a['goals'] if goal['goal_id']=='9']
    if not (slot['scenario']=='S02'
            and all(a[k] == v for k,v in slot.items()) and a['full_window'] and not a['gate_pass']
            and a['ros_qualified'] and not a['positive_contact']
            and g9['accepted_g'] is not None and g9['outcome']=='canceled'
            and history[-1]['state']=='QUALIFIED_WINDOW' and history[-1]['host_returncode']==0
            and proof['actual_window']['end']==140. and all(proof['engineering_checks'].values())
            and original['end_reason']=='simulation_budget' and original['run_integrity']
            and original['final_request_ownership']['closed']
            and not original['final_request_ownership']['unresolved_requests']
            and not any(original['final_request_ownership']['unterminated_UUIDs'].values())):
        raise ValueError('Only an originally closed S02 window with a canceled ninth goal is reviewable')
    run.run_batch.verify_post_exit(proof,read(TASK/'prepared'/f'{name}.json')['slot'])
    if slot['variant']=='NR':
        if not (a['native_qualified'] and not a['lease_audit']
                and a['gate_failures']==['action_evidence_gap'] and g9['terminal_g']==140.
                and g9['raw_terminal_g'] is None and g9['terminal_source']=='observer_status_receipt'
                and [g['goal_id'] for g in a['goals'] if g['uuid'] and not g['uuid_verified']]==['9']
                and g9['uuid'] in original['final_request_ownership']['owned_goals'][g9['robot']]):
            raise ValueError('NR requires verified monitoring and only budget-censored action 9')
        return dict(session=slot['session'],audit=run.relative(TASK/'audit'/f'{name}.json'),
                    proof=history[-1]['proof'],gate_pass=False,original_state='REVIEW_REQUIRED',
                    reason='Unreserved control, action 9 right-censored at G140. Co-occupancy retained.',
                    uuid=g9['uuid'],overlap_s=a['overlap_s'],
                    permission='Independent S07 diagnostics only. Does not qualify S02 or exploration.')
    lease = a['lease_audit']['leases'][-1]
    if not (name in ('n1a','n1b') and not a['cooccupied'] and not a['unauthorized_occupancy']
            and not a['lease_audit']['journal_errors'] and not a['lease_audit']['violations']
            and len(a['visits'])==3 and all(v['lease_verified'] and v['crossed'] for v in a['visits'][:2])
            and final['goal_ids']==['7','8','9'] and final['entered_from_start']
            and final['handback_g'] is None and lease['retained_to_stop'] and lease['lease_id']==final['lease_id']):
        raise ValueError('Unexpected reservation failure')
    if name=='n1a':
        witness = a['native_witness']
        guard = read(TASK/name/'controller/nav-progress-guard.json')
        stall, = [e for e in guard['events'] if e['kind']=='stall_cancel_requested' and e['uuid']==g9['uuid']]
        if not (set(a['gate_failures'])=={'contact_stream_gap','passage_or_handoff_unverified'}
                and not a['native_qualified'] and witness['last_sim_ns']==26334000000
                and witness['reason']=='SIGINT' and witness['packets']==26334
                and witness['serialization_errors']==0 and final['last_occupied_g']==140.
                and final['confirmed_clear_g'] is None and g9['uuid_verified']
                and g9['raw_status']==5 and g9['terminal_g']==130.09
                and stall['source_odom_ns']-stall['anchor_ns'] >= 20_000_000_000
                and stall['displacement_m'] < .5):
            raise ValueError('The S02 C1 monitored prefix or stall evidence changed')
        return dict(session=slot['session'],audit=run.relative(TASK/'audit'/f'{name}.json'),
                    proof=history[-1]['proof'],gate_pass=False,original_state='REVIEW_REQUIRED',
                    reason='S02 goal 9 canceled by progress guard. Third lease still occupied at G140.',
                    uuid=g9['uuid'],held_lease=lease['lease_id'],stall=stall,
                    native_contact_full_window='unknown',native_witness=witness,
                    native_queue_warning=run.relative(TASK/name/'gazebo_logs/default.log')+'#L75',
                    permission='Remaining unconsumed fixed diagnostics only. No S02 or exploration qualification.')
    if not (set(a['gate_failures'])=={'action_evidence_gap','passage_or_handoff_unverified'}
            and a['native_qualified'] and final['confirmed_clear_g'] is not None
            and g9['terminal_g']==140. and g9['raw_terminal_g'] is None):
        raise ValueError('The S02 C2 censored terminal changed')
    return dict(session=slot['session'],audit=run.relative(TASK/'audit'/f'{name}.json'),
                proof=history[-1]['proof'],gate_pass=False,original_state='REVIEW_REQUIRED',
                reason='S02 goal 9 was canceled at the G140 stop. No final lease handback.',
                uuid=g9['uuid'],held_lease=lease['lease_id'],physical_clear_g=final['confirmed_clear_g'],
                permission='Remaining unconsumed fixed diagnostics only. Does not qualify S02 or permit exploration.')


def execute(slot):
    name = slot['identity']
    prepared = read(TASK/'prepared'/f'{name}.json')
    if (base.states(TASK,name) or (TASK/'ready'/f'{name}.json').exists()
            or prepared['ready']['exp08_fixed']['slot'] != slot
            or prepared['slot']['session_id'] != slot['session']):
        raise ValueError('This slot has been consumed or differs from its signed order')
    base.invoke([sys.executable,'-B','tools/exp02/run.py','--task',TASK.name,'run',name],TASK/f'{name}.run.log')
    if base.states(TASK,name)[-1]['state'] != 'QUALIFIED_WINDOW':
        raise RuntimeError('Original closure failed')
    base.invoke([sys.executable,'-B','-m','tools.exp08.fixed_audit',run.relative(TASK/name)],
                TASK/f'{name}.audit.log')
    path = TASK/'audit'/f'{name}.json'
    result = read(path)
    if any(result[k] != v for k,v in slot.items()):
        raise ValueError('Unexpected fixed identity')
    keys = ('full_window','success_count','goal_count','completion_s','overlap_s','positive_contact',
            'ros_qualified','native_qualified','lease_verified','passage_complete',
            'clearance_count','clearance_successes','gate_pass','gate_failures')
    base.record(TASK,slot,'AUDITED' if result['gate_pass'] else 'REVIEW_REQUIRED',
                diagnostic_after_gate_failure=True,audit=run.relative(path),**{k:result[k] for k in keys})
    if not result['gate_pass']:
        raise RuntimeError(f"{name}: {result['gate_failures']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('review','collect','retry'))
    parser.add_argument('identity')
    parser.add_argument('--reason')
    args = parser.parse_args()
    with (TASK/'batch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        manifest = read(TASK/'plan.json')
        if manifest != fixed.schedule(TASK,SESSION_BASE):
            raise ValueError('Original schedule changed')
        slots = manifest['slots']
        progress = base.lines(TASK/'progress.jsonl')
        records = base.lines(REVIEW) if REVIEW.exists() else []
        for i,row in enumerate(progress):
            slot = base.active(TASK,slots[i])
            n = slot['identity']
            if (row['identity'],row['session']) != (n,slot['session']):
                raise ValueError('Progress differs from scheduled prefix')
            if row['state']=='AUDITED' and read(TASK/'audit'/f'{n}.json')['gate_pass']:
                continue
            if row['state']!='REVIEW_REQUIRED':
                raise ValueError('Unsupported prior state')
            evidence = budget_review(slot)
            if args.operation=='review' and args.identity==n and i==len(progress)-1:
                if any(e['slot']==n for e in records):
                    raise ValueError('Already reviewed')
                print(run.run_batch.append(REVIEW,n,'DIAGNOSTIC_REVIEW',**evidence))
                return
            prior, = [r for r in records if r['slot']==n and r['state']=='DIAGNOSTIC_REVIEW']
            if any(prior[k]!=v for k,v in evidence.items()):
                raise ValueError('Prior review differs from the evidence')
        if args.operation=='review' or not records or len(progress)>=len(slots):
            raise ValueError('No next fixed diagnostic')
        slot = base.active(TASK,slots[len(progress)])
        if slot['identity'] != args.identity:
            raise ValueError('Only the next scheduled diagnostic can be collected')
        if args.operation=='retry':
            if not args.reason:
                raise ValueError('A documented pre-autonomy failure is required')
            args.action = 'retry'
            with patch.object(base,'prepare',fixed.prepare):
                return base.review(TASK,slot,args)
        execute(slot)


if __name__=='__main__':
    main()
