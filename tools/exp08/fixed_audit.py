"""Post-exit audit of the original visits and any conditional same-lease clearance."""
import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tools.exp02 import analyze as physical
from tools.exp03 import analyze as leases
from tools.exp08.fixed import ENTRIES, ROOT, base, read, run
from tools.exp08.fixed_orders import FIXTURES, build, with_clearance
from tools.tb_passage import audit as passage


def unauthorized_frames(tracks, grants):
    """Check the whole footprint window, including gaps between leases."""
    return [dict(robot=robot,g=g) for robot,(times,distances) in tracks.items()
            for g,distance in zip(times,distances,strict=True) if distance <= 0
            and not any(lease['owner'] == robot and lease['grant']['sim'] <= g
                        and (not lease['release'] or g < lease['release']['sim']) for lease in grants)]


def visit_evidence(slot,goals,plan,ledger,model,tracks,corners,resource,gap):
    """Include the optional motion in its original visit, never as a new grant."""
    scene = slot['scenario']
    sides = dict(passage.SIDES['S01' if scene=='S07' else scene])
    if plan:
        chains = {tuple(row['registered_goal_chain']):row['goal_chain'] for row in ledger['leases']}
        extended = []
        for visit in plan['visits']:
            original = tuple(visit['goal_ids'])
            actual = chains.get(original,list(original))
            sides[tuple(actual)] = sides[original]
            extended.append(dict(visit,goal_ids=actual))
        plan = dict(plan,visits=extended)
    with patch.dict(passage.SIDES,{scene:sides}):
        return list(passage.visits(slot,goals,plan,ledger,model,tracks,corners,resource,gap))


def recovery_verdict(ledger, goals, scenario):
    """EXP-03's cancellation-only diagnostic stays intact for the old fixture.

    S02 also admits a successful action with continued occupancy. An independent
    Gazebo footprint can already be clear while the larger 0.30 m online disk
    still intersects. Report both witnesses; only credit a real subsequent exit.
    """
    rows = []
    for lease in ledger['leases']:
        raw = lease['recovery']
        if not raw:
            continue
        e = raw['attempt']
        old, new = goals[e['original_goal_id']],goals[e['goal_id']]
        sample = e['sample']
        attached = (old['uuid_verified'] and old['uuid'] == e['original_uuid']
                    and old['robot'] == new['robot'] == lease['owner']
                    and old['token'] == e['original_token'] and old['raw_status'] == e['original_raw_status']
                    and old['raw_terminal_g'] <= e['original_terminal_g'] < e['sim']
                    and e['original_A0_terminal_ack'] and old['a0_terminal_ack_g'] <= e['sim'])
        stopped = (0 <= e['sim']-sample['owner_pose_g'] <= .25+1e-8
                   and math.hypot(*sample['owner_velocity'][:2]) < .01
                   and abs(sample['owner_velocity'][2]) < .03 and sample['exit_probes'] > 0)
        if scenario == 'S07':
            attached = attached and raw['recovery_trigger_verified'] and old['raw_status']==5
        passed = bool(attached and stopped and raw['runtime_fresh_owner_occupied_at_attempt']
                      and new['uuid_verified'] and new['success']
                      and new['requested_merge_map_target'] == sample['clearance_target']
                      and raw['distinct_accepted_clearance_uuid'] == new['uuid']
                      and raw['clearance_terminal_ack_verified']
                      and lease['verdict']=='confirmed_clear_before_release')
        rows.append(dict(lease_id=lease['lease_id'], original_uuid=old['uuid'], uuid=new['uuid'],
                         original_outcome=old['outcome'], stationary=stopped,
                         independent_occupied=raw['independent_owner_occupied_at_attempt_sample'],
                         verified=passed))
    return rows


def failures(data):
    errors = []
    if not data['full_window']:
        errors.append('incomplete_window')
    if not data['ros_qualified'] or not data['native_qualified']:
        errors.append('contact_stream_gap')
    if data['positive_contact']:
        errors.append('observed_contact')
    if any(g['uuid'] and not g['uuid_verified'] for g in data['goals']):
        errors.append('action_evidence_gap')
    if data['variant']=='NR':
        return errors
    if data['unauthorized_occupancy']:
        errors.append('occupancy_without_grant')
    if data['cooccupied'] or not data['lease_verified'] or not all(v['crossed'] for v in data['visits']):
        errors.append('passage_or_handoff_unverified')
    if data['clearance_count'] != len(data['recoveries']) or not all(r['verified'] for r in data['recoveries']):
        errors.append('clearance_unverified')
    if data['scenario']=='S07':
        if not (data['relay'] and data['relay']['verified'] and len(data['holds'])==1
                and data['holds'][0]['verified'] and data['clearance_count']==1
                and len(data['faults'])==1 and data['faults'][0]['verified']):
            errors.append('delay_or_cancellation_unverified')
    return errors


def audit(case):
    task, name = case.parent, case.name
    proof = passage.check_exit(case.relative_to(ROOT))
    slot = base.slot_for(task,name)
    ready = read(task/'ready'/f'{name}.json')
    if (ready['exp08_fixed']['slot'] != slot or proof['actual_attempt_count'] != 23
            or not all(proof['engineering_checks'].values())
            or read(task/f'{name}.admission-used.json')['ready_sha256']
                != run.digest(task/'ready'/f'{name}.json')):
        raise ValueError('Unverified EXP-08 readiness, closure or fixed window')
    with patch.multiple(passage,build=build,FIXTURES=FIXTURES,ENTRIES=ENTRIES):
        order = passage.check_workorder(case,slot,proof)
    with patch.dict(passage.SIDES,S07=passage.SIDES['S01']):
        plan = passage.plan_audit(order,slot['scenario'])
    resource, = order['resources']
    rid = resource['id']
    original_count = len(order['goals'])
    observed = None
    if 'exp08_clearance' in order:
        order = with_clearance(order)
        observed = task/'audit'/f'{name}.analysis-order.json'
        observed.parent.mkdir(exist_ok=True)
        if not observed.exists():
            run.save(observed,order)
        elif read(observed) != order:
            raise ValueError('Existing supplemental analysis order changed')
    options = SimpleNamespace(workorder=observed, observer=None, native=None, wait_trace=None,
        calibration=ROOT/'local-runs/e02cal/run-20261210-140904/summary.json',
        clock_max_age=.5,model_gap=.30,contact_gap=.25,contact_merge_gap=.15,
        native_gap=.010,native_merge_gap=.005,footprint_risk=.05,plan_max_age=2.,plan_endpoint_tolerance=.50)
    summary, model, _, _, _ = physical.load_case(case,options)
    q = summary['qualification']
    full = all(q[k] for k in ('autonomy_started','original_post_exit_qualified','full_window_clock',
                              'observer_closed','paired_model_coverage'))
    corners = summary['body_footprint_corners_m']
    tracks = leases.footprint_series([resource],model,corners)
    journal = list(physical.jsonl(case/'controller/allocation-events.jsonl'))
    goals = passage.goal_evidence(summary['task_goals'],journal,slot['session'])
    holds, relay = leases.motion_evidence(case,order,ready,summary)
    ledger = {}
    if plan:
        installed, = (e for e in journal if e['kind']=='exp08_fixed_executor')
        expected = {'S01':'CheckedDispatch','S02':'ClearanceDispatch','S07':'DelayDispatch'}
        if (installed['session'] != slot['session'] or installed['solver'] != plan['algorithm']
                or installed['visits'] != plan['visits'] or installed['dispatch'] != expected[slot['scenario']]):
            raise ValueError('Runtime reservation executor differs from sealed visits')
        ledger = leases.audit_leases(order,summary['task_goals'],journal,tracks,order['window_g'],
                                     options.model_gap,holds,slot['session'])
    elif any(e['kind'].startswith((leases.PREFIX,'exp08_fixed_')) for e in journal):
        raise ValueError('Reservation in NR control')
    visits = visit_evidence(slot,goals,plan,ledger,model,tracks[rid],corners,resource,options.model_gap)
    handoffs = ledger.get('handoffs',[])
    verified = None
    if plan:
        verified = bool(ledger['profile_event'] and ledger['close_events'] and not ledger['violations']
            and not ledger['journal_errors'] and all(v['lease_verified'] for v in visits)
            and [l['goal_chain'] for l in ledger['leases']] == [v['goal_ids'] for v in visits]
            and len(handoffs) == len(visits)-1
            and all(h['journal_release_preceded_grant'] and h['previous_owner_occupied_at_grant'] is False
                    and h['previous_release_independently_confirmed'] for h in handoffs))
    observed = summary['resource_evidence'][rid]
    intervals = sorted(t for p in observed['simultaneous_base_in_region'].values() for t in p['intervals_g'])
    overlap = hi = 0.
    for start,end in intervals:
        overlap += max(0.,end-max(hi,start))
        hi = max(hi,end)
    samples = leases.paired_footprints(tracks)[rid]
    cooccupied = bool(intervals or any(p['simultaneous_occupied_samples'] for p in samples.values()))
    raw = passage.raw_ros_contacts(task/'observe'/f'{name}.jsonl')
    native = summary['native_contact']
    n = native['observed_non_ground_episodes']
    positive = bool(raw or n or any(k != 'ground' and v for k,v in summary['contact']['model_event_counts'].items()))
    ordinary = [goals[str(i)] for i in range(1,original_count+1)]
    extra = [g for g in goals.values() if int(g['goal_id']) > original_count and g['attempt_g'] is not None]
    successes = sum(g['success'] for g in ordinary)
    done = successes == original_count
    last = max(g['terminal_g'] for g in ordinary) if done else None
    data = dict(slot,full_window=full,goal_count=original_count,success_count=successes,
                clearance_count=len(extra),clearance_successes=sum(g['success'] for g in extra),
                recoveries=recovery_verdict(ledger,goals,slot['scenario']) if plan else [],
                holds=holds,relay=relay,faults=[l['fixture_cancellation'] for l in ledger.get('leases',[])
                                              if l['fixture_cancellation']],
                all_goals_succeeded=done,completion_g=last,completion_s=last-20 if done else None,
                passage_complete=full and done and all(v['crossed'] for v in visits),
                overlap_s=overlap if full else None,cooccupied=cooccupied,
                unauthorized_occupancy=unauthorized_frames(tracks[rid],ledger['leases']) if plan else None,
                min_base_gap_m=min(p['minimum_base_clearance_m'] for p in summary['pair_proximity'].values()),
                ros_qualified=q['eligible_for_monitored_stream_comparison'],
                native_qualified=q['eligible_for_native_stream_comparison'],
                positive_contact=positive,raw_ros_contacts=raw,native_witness=native['witness'],
                native_contacts=n if n or (native['witness'] or {}).get('packets') else None,
                lease_verified=verified,discrete_plan=plan,goals=list(goals.values()),visits=visits,
                handoffs=handoffs,resource=observed,paired_samples=samples,lease_audit=ledger)
    errors = failures(data)
    return dict(data,gate_pass=not errors,gate_failures=errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',type=Path)
    case = parser.parse_args().case.resolve()
    data = audit(case)
    out = case.parent/'audit'/f'{case.name}.json'
    out.parent.mkdir(exist_ok=True)
    text = json.dumps(data,allow_nan=False,indent=2,default=lambda scalar:scalar.item())
    with out.open('x') as stream:
        stream.write(text+'\n')
    print(case.name,data['gate_pass'],data['gate_failures'])


if __name__ == '__main__':
    main()
