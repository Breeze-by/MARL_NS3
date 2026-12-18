"""Post-exit T98, physical, policy, lease and independent route evidence."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import subprocess
from unittest.mock import patch

from tools.exp02 import analyze as physical, run
from tools.exp05.maps_audit import read, save
from tools.tb_compare import audit as original, prepare
from tools.tb_t98 import audit as t98
from .batch import DECISION, sources
from .explore_config import BUDGET, VERSION
from .plan import check_manifest, condition, metadata, selected_entries


def validate_order(case, ready):
    task = case.parent
    plan = check_manifest(task,read(task/'plan.json'))
    slot = prepare.slot_for(task,case.name)
    meta = metadata(plan,slot)
    order = read(Path(ready['exp02']['workorder']))
    config = ready['exp05_maps']
    coord = ready['coordination_variant']
    hq, launcher = selected_entries(config)
    if (meta != ready['exp08'] or meta != order['exp08']
            or ready['exp08_scope_decision'] != run.relative(DECISION)
            or order['exp08_scope_decision'] != ready['exp08_scope_decision']
            or ready['tb_t98']['id'] != 'central-quality-t98-v1'
            or ready['evaluation']['entry'] != 'tools/exp08/audit.py'
            or coord['hq_bootstrap'] != hq or coord['localization_launcher'] != launcher
            or ready['source_sha256_relative_worktree']['gz01/run_case.py'] !=
               ready['exp02']['source_bindings'][ready['tb_t98']['runner']]):
        raise ValueError('Unexpected work order, runner, variant or HQ')
    with patch.multiple(prepare,condition=condition,sources=sources):
        original.scene_inputs(read(Path(ready['scene_relative_phase'])),ready)
    return meta


def lease_receipts(case, ready, slots):
    """Same F1 and EXP-05 selectors as C0. Only dispatch is mediated."""
    from room_coordination import route_admission

    task, name = case.parent, case.name
    used = read(task/f'{name}.admission-used.json')
    boot = read(case/'exp02-hq-bootstrap.json')
    session = ready['network']['session_id']
    config = ready['exp05_maps']
    variant = config['assignment_variant']
    coord = ready['coordination_variant']
    if (run.digest(task/'ready'/f'{name}.json') != used['ready_sha256']
            or ready['case_relative_phase'] != str(case) or boot['session'] != session
            or boot['source_bindings'] != ready['exp02']['source_bindings']
            or boot['argv'][:2] != ['-B','/mnt/'+coord['hq_bootstrap']]):
        raise ValueError('Consumed work order or dispatch entry mismatch')
    capture = {'exp05_selector_action','exp05_selector_applied','traditional_real_decision',
               'rl_joint_action','goal_reserved','gz01_allocation_wall','exp02_hq_workorder',
               'room_counterflow_applied','exp04_candidates','goal_terminal','wait'}
    events = defaultdict(list)
    for index,row in enumerate(physical.jsonl(case/'controller/allocation-events.jsonl')):
        kind = row['kind']
        if kind in ('rl_real_inference','exp03_h11_installed','exp03_h11_intent',
                    'room_plain_selector_action','room_plain_selector_applied'):
            raise ValueError(f'Unexpected HQ component {kind}')
        if kind.startswith('exp08_'):
            if (row['session_id'] != session or row['coordination_variant'] != config['coordination_variant']):
                raise ValueError('Mixed coordinator events')
            events[kind].append(dict(row,journal_index=index))
        elif kind=='exp02_nav2_plan' and row['association']=='frame_stamp_endpoint':
            events['plan_receipts'].append({k:row[k] for k in
                  ('robot','associated_request_uuid','owner_token','plan_g')})
        elif kind in capture:
            events[kind].append(row)
        elif kind.startswith('rl_actual_nav2_goal_') or kind == 'a0_safety_ack':
            events['commands'].append(row)
    route, = events['room_counterflow_applied']
    order, = events['exp02_hq_workorder']
    applied, = events['exp05_selector_applied']
    installed, = events['exp08_installed']
    events['reference'] = events['exp05_selector_action']
    if not (order['mode']=='exploration' and order['frontier_policy_and_c0_route_checks']
            and order['map']==config['map'] and order['workorder']=='/mnt/'+ready['exp02']['workorder']
            and route['revision']==coord['coordination_revision']==route_admission.REVISION
            and route['prefix_m']==route_admission.PREFIX_M
            and route['separation_m']==ready['actual_parameters']['initial_route_pair_centreline_separation_m']
            and route['pid']==applied['pid']==installed['pid']
            and installed['revision']==VERSION and installed['budget']==BUDGET
            and coord['plain_marker']=='exp05_selector_applied'
            and coord['plain_revision']==applied['revision']=='exp05-f0-c0-v1'
            and all((e['variant'],e['revision'],e['session_id'])==(variant,applied['revision'],session)
                    for e in (applied,*events['reference']))):
        raise ValueError('Unverified F1, C0 restrictions, selector or reservation installer')
    for seq,(d,f,stamp) in enumerate(zip(events['traditional_real_decision'],events['exp04_candidates'],
                                         slots,strict=True),1):
        obs = d['observed_state_and_candidates']
        if (d['sequence']!=seq or d['decision_id']!=seq or d['arm']!='traditional' or d['nn_forward_expected']
                or obs['joint_assignment_rule']!='maximum-participation-v1'
                or round(obs['sim_stamp']*t98.NS)!=stamp or f['variant']!='F1'
                or f['decision_id']!=seq or f['map_version']!=obs['map_version']
                or f['candidates']!=obs['candidates']):
            raise ValueError(f'Unexpected F1 candidate receipt or decision at {seq}')
    return variant, session, events


def bind_submissions(events, actions):
    """Associate each fresh request with its original reservation, never just a time slot.

    EXP-05 compares selection IDs. EXP-08 can queue a legal intention with its
    original token and submit it later. Keep both timestamps and both IDs.
    """
    reserved = {(e['robot'],e['token']):e for e in events['goal_reserved']}
    queued = {(e['robot'],e['token']):e for e in events['exp08_wait'] if e.get('token') is not None}
    ended = {(e['robot'],e['token']):e for e in events['exp08_wait_end'] if e.get('token') is not None}
    if len(reserved)!=len(events['goal_reserved']):
        raise ValueError('More than one reservation of the same token')
    used = set()
    for uuid,action in actions.items():
        key = action['robot'],action['token']
        token = reserved[key]
        selected, submitted = token['decision_id'],action['decision_id']
        if key in used or action['request_g'] < token['sim'] or submitted < selected:
            raise ValueError(f'{uuid}: unowned, duplicate or backdated request')
        if key in queued:
            first, last = queued[key], ended[key]
            if (first['decision_id'] != selected or first['target']!=action['goal'] or first.get('uuid')
                    or last['outcome']!='granted' or last['sim']<first['sim']
                    or action['request_g']<last['sim']):
                raise ValueError(f'{uuid}: queue and actual submission disagree')
        elif submitted != selected:
            raise ValueError(f'{uuid}: delayed request without a queue')
        used.add(key)
        action.update(decision_id=selected, selection_decision_id=selected,
                      submit_decision_id=submitted, queued=key in queued)
    for key in queued.keys()-used:
        if key not in reserved or ended[key]['outcome']!='withdrawn' or not any(
            (e['robot'],e['token'])==key and e['uuid'] is None and e['status']=='queued_unsubmitted'
            for e in events['goal_terminal']):
            raise ValueError(f'{key}: queued token has no acknowledged closure')


def check_actions(case, ready, slots, report, receipts):
    from tools.exp05 import audit

    variant,session,events = receipts
    sequence, actions = audit.read_actions(case)
    if not slots:
        if (report['task_goals'] or actions or any(events[k] for k in
                ('reference','rl_joint_action','gz01_allocation_wall','goal_reserved','exp08_intent'))):
            raise ValueError('Action before the first authorized slot')
        return dict(case=case.name,variant=variant,session=session,totals={'decisions':0},decisions=[],
                    actions={}, reserved_without_request=[], robots={n:dict(motion_m=r['measured_path_length_m'])
                                                                    for n,r in report['robot_motion'].items()})
    bind_submissions(events,actions)
    # The unmodified intent/dispatch verifier's input key was named after its
    # first experiment. Adapt the event collection in memory; log IDs remain EXP-08.
    verification = dict(events,exp03_h11_intent=events['exp08_intent'])
    with (patch.object(audit,'receipts',return_value=(variant,session,verification)),
          patch.object(audit,'read_actions',return_value=(sequence,actions))):
        checked = audit.analyze(case,maps=False)
    for action in actions.values():
        action['decision_id'] = action['submit_decision_id']
    return checked


def observed_model(case,ready,window):
    """Recover only the independent model stream when a prior analysis was interrupted."""
    observer = Path(ready['exp02']['observer'])
    rows = (dict(r,g=t) for r in physical.jsonl(observer)
            if r['kind']=='model_states' and (t:=physical.time_tag(r,.5)) is not None)
    return physical.model_samples(rows,window['start'],window['end'],('tb1','tb2','tb3'))[0]


def audit_exploration(case, proof):
    from .passage_audit import evaluate, no_reservation

    task, name = case.parent, case.name
    ready = read(task/'ready'/f'{name}.json')
    exp = validate_order(case,ready)
    runtime = original.check_runtime(case,ready,proof)
    slots = t98.decision_prefix(proof)
    window = proof['actual_window']
    end = round(window['end']*t98.NS)
    reason = proof['original_end_reason']
    session = ready['network']['session_id']
    online = read(case/'t98-online.json')
    ref = t98.load_ready_reference(ready,original.ROOT)
    measured = t98.audit_capture(case/'central-map-capture',ref,start_ns=t98.START_NS,end_ns=end)
    coverage = t98.check_thresholds(online,measured,session,end,reason)
    coord = ready['exp05_maps']['coordination_variant']
    if coord=='C0':
        report = t98.physical_audit(case,ready,window)
        checked = t98.action_audit(case,ready,slots,report)
        passage = no_reservation(case)
    else:
        # Collect the model poses in the same pass as the standard OBS audit.
        poses = {}
        load = physical.load_case

        def capture(*args,**kwargs):
            result = load(*args,**kwargs)
            poses.update(result[1])
            return result

        with patch.object(physical,'load_case',capture):
            report = t98.physical_audit(case,ready,window)
        receipts = lease_receipts(case,ready,slots)
        checked = check_actions(case,ready,slots,report,receipts)
        passage = evaluate(case,ready,window,report,receipts[2],
                           poses or observed_model(case,ready,window))
    contact, raw, positive = t98.contact_evidence(report,Path(ready['exp02']['observer']),end)
    eligible = coverage['status'] in ('reached','not_reached_within_budget')
    qualified = eligible and not positive and not passage['violations']
    stalls = read(case/'controller/nav-progress-guard.json')['events']
    progress = {e['uuid'] for e in stalls if e['kind']=='stall_cancel_requested'
                and t98.START_NS <= e['source_odom_ns'] <= end}
    canceled = {e['uuid'] for e in stalls if e['kind']=='stall_failed_target_after_real_canceled'}
    terminated = {u for u,a in checked['actions'].items()
                  if a.get('raw_status')==5 and a['terminal_g']<=window['end']}
    # Defer masks can produce different WAIT actions than the unaltered F1 policy.
    # Record the original decisions independently from the physical allocator.
    waits = report['waiting']['decision_wait_samples']
    original_wait = {(round(d['g']*t98.NS),f'tb{i}') for d in checked['decisions']
                     for i,c in enumerate(d['choices'],1) if c==-2}
    wait = Counter(s['condition'] for s in waits if (round(s['g']*t98.NS),s['robot']) in original_wait)
    checked.update(exp08=exp, frontier_variant='F1',coordination_variant=coord,
                   fixed_seeds=ready['fixed_seeds'], map=ready['map'],reference=ready['exp05_maps']['reference'],
                   coverage=coverage, contact=contact, raw_ros_contacts=raw, positive_contact=positive,
                   runtime=runtime, actual_window=window, end_reason=reason, full_window=end>=t98.DEADLINE,
                   passage=passage, observed_window_qualified=qualified, wait_by_condition=wait,
                   dispatch_wait_by_condition=Counter(s['condition'] for s in waits),
                   progress_canceled=sorted(progress & canceled & terminated),
                   original_run_stop_network_qualification=proof['original_run_stop_network_qualification'])
    save(task/'audit'/f'{name}.json',checked)
    print(name,reason,coverage['T95_s'],coverage['T98_s'],passage['strict_handoffs'],passage['violations'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--evaluate',action='store_true',help=argparse.SUPPRESS)
    args = parser.parse_args()
    case = args.case.resolve().relative_to(original.ROOT)
    proof = t98.check_exit(case)
    if args.evaluate:
        audit_exploration(case,proof)
    else:
        subprocess.run(['bash','net01/ros-python.sh','-m','tools.exp08.audit','--evaluate',case],
                       cwd=original.ROOT,check=True)


if __name__=='__main__':
    main()
