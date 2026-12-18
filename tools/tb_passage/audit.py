"""Post-exit Waffle passage evidence, from fixed requests to actual clearance."""
import argparse
from bisect import bisect_left
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from tools.exp02 import analyze as physical
from tools.exp03 import analyze as leases
from tools.tb_compare.audit import check_exit
from tools.tb_compare.batch import raw_ros_contacts
from tools.tb_passage.batch import ENTRIES, ROOT, read, slot_for
from tools.tb_passage.workorder import FIXTURES, SOURCE, build


# Each visit has one entrance and one intended exit. The two tb2 visits to
# the passing bay must be associated with different physical intervals.
SIDES = {
    'S01': {('4',): ('west','east'), ('5',): ('south','north')},
    'S02': {('2','4'): ('east','north'), ('5','6'): ('west','east'),
            ('7','8','9'): ('north','west')},
}


def check_workorder(case, slot, proof):
    task, name = case.parent, case.name
    ready = read(task/'ready'/f'{name}.json')
    order = read(task/'workorders'/f'{name}.json')
    scenario, variant = slot['scenario'], slot['variant']
    expected = dict(build(scenario,variant), physical_case_id=name, window_g=[20,140])
    scene = read(SOURCE/'scenes'/f'{FIXTURES[scenario]}.json')
    runtime = read(case/'exp02-hq-bootstrap.json')
    result = read(case/'result.json')
    driver = read(case/'loaded-driver.json')
    original = read(SOURCE/FIXTURES[scenario]/'loaded-driver.json')
    process, = [s.split() for s in (case/'processes.txt').read_text().splitlines()
                if ' gzserver ' in s and s.split()[0] == str(result['gzserver_pid'])]
    native = proof['original_native_effective']
    if not (order == expected and ready['tb_passage'] == slot and ready['exp02']['phase'] == 'tb_passage'
            and ready['network']['session_id'] == runtime['session'] == slot['session']
            and ready['network']['direct_reference'] and ready['network']['ros_delay']['condition'] == 'A0'
            and ready.get('exp03',{}).get('variant','NR') == variant
            and runtime['argv'][:2] == ['-B','/mnt/'+ENTRIES[variant]]
            and runtime['source_bindings'] == ready['exp02']['source_bindings']
            and read(ROOT/ready['scene_relative_phase']) == dict(scene, physics_seed=slot['physics_seed'])
            and driver['pid'] == result['gzserver_pid'] and driver['sha256'] == original['sha256']
            and sha256((case/'effective_contact_robot.sdf').read_bytes()).hexdigest()
                == ready['expected_effective_robot_sha256']
            and f"--seed={slot['physics_seed']}" in process
            and (native['rng_seed'],native['rng_run']) == (slot['network_seed'],1)):
        raise ValueError(f'{name}: fixed tasks, dispatch entry or scene mismatch')
    return order


def plan_audit(order, scenario):
    """Check every arrival at the resource, including a repeated visit by one robot."""
    plan = order.get('exp03_discrete_plan')
    if not plan:
        return None
    rid = order['resources'][0]['id']
    checks = leases.discrete_plan_evidence(plan,[rid])
    # The historical discrete_resource_order includes only a path's first visit.
    checks.pop('discrete_resource_order')
    arrivals = sorted((i, key if scenario=='S02' else order['goals'][int(key)-1]['robot'])
                      for key,path in plan['paths'].items() for i,node in enumerate(path)
                      if node == rid and (i == 0 or path[i-1] != rid))
    visits = plan['resource_visits']
    chains = [v['goal_ids'] for v in visits]
    if not (checks['valid_and_conflict_free'] and checks['reported_cost_matches']
            and arrivals == [(v['step'],v['robot']) for v in visits]
            and {tuple(c) for c in chains} == SIDES[scenario].keys()
            and chains == leases.claimed_resources(order)[rid]['goal_chains']
            and all(v['resource'] == rid and all(order['goals'][int(g)-1]['robot']==v['robot']
                    for g in v['goal_ids']) for v in visits)):
        raise ValueError('Discrete path, visit sequence and registered chains disagree')
    return dict(checks, paths=plan['paths'], visits=visits)


def goal_evidence(goals, journal, session):
    by_uuid = defaultdict(list)
    for e in journal:
        if e['kind'] in ('rl_actual_nav2_goal_request','rl_actual_nav2_goal_response',
                         'rl_actual_nav2_goal_result','a0_safety_ack'):
            by_uuid[e.get('robot'),e.get('token'),e.get('request_uuid')].append(e)
    out = {}
    for g in goals:
        action = leases.native_action(g,by_uuid,session)
        matched = (bool(g['uuid']) and action['a0_request_registered']
                   and all(action[k] is not None for k in ('request_g','response_g','raw_terminal_g',
                                                           'a0_response_ack_g','a0_terminal_ack_g'))
                   and action['raw_terminal'] == g['observed_terminal']
                   and not g['terminal_evidence_disagreement'])
        fields = ('goal_id','robot','target','requested_merge_map_target','release_g','attempt_g',
                  'uuid','token','accepted_g','outcome','terminal_g','terminal_source')
        row = {k:g[k] for k in fields}
        delay = g['request_g']-g['release_g'] if g['request_g'] is not None else None
        out[g['goal_id']] = dict(row, **action, request_delay_s=delay, uuid_verified=matched,
                                 success=matched and g['outcome']=='succeeded')
    return out


def outside(box, pose, corners, side):
    p = physical.poly_batch(np.asarray([pose]),np.asarray(corners))[0]
    axis = 0 if side in ('west','east') else 1
    if side in ('west','south'):
        return bool(p[:,axis].max() < box[axis])
    return bool(p[:,axis].min() > box[axis+2])


def visits(slot, goals, plan, ledger, model, series, corners, resource, gap):
    routes = SIDES[slot['scenario']]
    chains = [tuple(v['goal_ids']) for v in plan['visits']] if plan else list(routes)
    grants = {tuple(l['goal_chain']):l for l in ledger.get('leases',[])}
    for i,chain in enumerate(chains):
        first, last = goals[chain[0]], goals[chain[-1]]
        owner, request = first['robot'], first['request_g']
        start_side, end_side = routes[chain]
        lease = grants.get(chain)
        grant = lease['grant']['sim'] if lease else None
        release = lease['release'] if lease else None
        # Without a lease, stop at the next visit by this robot, not the first
        # time it vacates the lane. A late re-entry can invalidate a clearance.
        stop = next((goals[c[0]]['request_g'] for c in chains[i+1:]
                     if goals[c[0]]['robot']==owner and goals[c[0]]['request_g'] is not None),140.)
        trace = series[owner]
        if lease:
            evidence = lease['footprint']
        elif request is not None:
            evidence = leases.clearance_evidence(trace,request,stop,140.,gap)
        else:
            evidence = {}
        enter, clear = evidence.get('first_occupied_g'), evidence.get('confirmed_clear_g')
        before = bisect_left(trace[0],enter)-1 if enter is not None else -1
        incoming = (before >= 0 and enter-trace[0][before] <= gap
                    and outside(resource['bounds'],model[owner][trace[0][before]],corners,start_side))
        outgoing = bool(evidence.get('confirmed_clear_by_release') and all(
            outside(resource['bounds'],model[owner][t],corners,end_side)
            for t in (evidence['first_clear_g'],clear)))
        active = next((goals[g]['uuid'] for g in chain if enter is not None
                       and goals[g]['accepted_g'] is not None and goals[g]['accepted_g'] <= enter
                       and (goals[g]['terminal_g'] is None or enter <= goals[g]['terminal_g'])), None)
        entry = lease['runtime_entry'] if lease else []
        controlled = None
        if plan:
            controlled = bool(lease and lease['verdict']=='confirmed_clear_before_release'
                and len(entry)==1 and entry[0]['goal_id'] in chain
                and leases.same_task(entry[0], goals[entry[0]['goal_id']])
                and [b['binding']['uuid'] for b in lease['bound_goals'] if b['accepted']]
                    == [goals[g]['uuid'] for g in chain]
                and all(goals[g]['uuid_verified'] and grant <= goals[g]['request_g']
                        <= goals[g]['raw_terminal_g'] <= release['sim'] for g in chain)
                and release['uuid']==last['uuid'])
        yield dict(goal_ids=list(chain), robot=owner, start_side=start_side, end_side=end_side,
                   uuids=[goals[g]['uuid'] for g in chain], release_g=first['release_g'],
                   grant_g=grant, release_to_grant_s=grant-first['release_g'] if lease else None,
                   first_request_g=request, request_delay_s=first['request_delay_s'],
                   entry_g=enter, entry_uuid=active, last_occupied_g=evidence.get('last_occupied_g'),
                   confirmed_clear_g=clear, entered_from_start=incoming, left_on_target_side=outgoing,
                   crossed=bool(incoming and outgoing and active),
                   end_goal_terminal_g=last['terminal_g'], end_goal_outcome=last['outcome'],
                   lease_id=lease['lease_id'] if lease else None,
                   online_entry_g=entry[0]['sim'] if entry else None,
                   online_entry_uuid=entry[0]['uuid'] if entry else None,
                   handback_g=release['sim'] if release else None,
                   handback_uuid=release['uuid'] if release else None,
                   verdict=lease['verdict'] if lease else None, lease_verified=controlled)


def audit(case):
    proof = check_exit(case.relative_to(ROOT))
    slot = slot_for(case.parent, case.name)
    order = check_workorder(case, slot, proof)
    resource, = order['resources']
    rid = resource['id']
    plan = plan_audit(order,slot['scenario'])
    options = SimpleNamespace(workorder=None,observer=None,native=None,wait_trace=None,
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
    goals = goal_evidence(summary['task_goals'],journal,slot['session'])
    ledger = {}
    if plan:
        ledger = leases.audit_leases(order,summary['task_goals'],journal,tracks,order['window_g'],
                                     options.model_gap,[],slot['session'])
    elif any(e['kind'].startswith(leases.PREFIX) for e in journal):
        raise ValueError('Unexpected reservation events in the unreserved control')
    visits_seen = list(visits(slot,goals,plan,ledger,model,tracks[rid],corners,resource,options.model_gap))
    handoffs = ledger.get('handoffs',[])
    verified = None
    if plan:
        releases = {v['lease_id']:v['handback_g'] for v in visits_seen}
        for h in handoffs:
            returned = releases[h['from_lease']]
            h['handback_to_grant_s'] = h['next_grant_g']-returned if returned is not None else None
        verified = bool(ledger['profile_event'] and ledger['close_events'] and not ledger['violations']
            and not ledger['journal_errors'] and all(v['lease_verified'] for v in visits_seen)
            and [l['goal_chain'] for l in ledger['leases']] == [v['goal_ids'] for v in visits_seen]
            and len(handoffs) == len(visits_seen)-1
            and all(h['journal_release_preceded_grant'] and h['previous_owner_occupied_at_grant'] is False
                    and h['handback_to_grant_s'] >= 0 for h in handoffs))

    # Take the union across robot pairs so a single triple occupancy is not counted three times.
    observed = summary['resource_evidence'][rid]
    intervals = sorted(t for p in observed['simultaneous_base_in_region'].values() for t in p['intervals_g'])
    overlap = hi = 0.
    for start,end in intervals:
        overlap += max(0., end-max(hi,start))
        hi = max(hi,end)
    samples = leases.paired_footprints(tracks)[rid]
    cooccupied = bool(intervals or any(p['simultaneous_occupied_samples'] for p in samples.values()))
    raw = raw_ros_contacts(case.parent/'observe'/f'{case.name}.jsonl')
    native = summary['native_contact']
    n = native['observed_non_ground_episodes']
    positive = bool(raw or n or any(k != 'ground' and v for k,v in summary['contact']['model_event_counts'].items()))
    successes = sum(g['success'] for g in goals.values())
    done = successes == len(goals)
    last = max(g['terminal_g'] for g in goals.values()) if done else None
    proximity = summary['pair_proximity']
    return dict(slot, full_window=full, goal_count=len(goals), success_count=successes,
                all_goals_succeeded=done, completion_g=last, completion_s=last-20 if done else None,
                passage_complete=full and done and all(v['crossed'] for v in visits_seen),
                overlap_s=overlap if full else None, cooccupied=cooccupied,
                min_base_gap_m=min(p['minimum_base_clearance_m'] for p in proximity.values()),
                pair12_gap_m=proximity['tb1/tb2']['minimum_base_clearance_m'],
                ros_qualified=q['eligible_for_monitored_stream_comparison'],
                native_qualified=q['eligible_for_native_stream_comparison'],
                positive_contact=positive, raw_ros_contacts=raw,
                native_contacts=n if n or (native['witness'] or {}).get('packets') else None,
                native_witness=native['witness'], lease_verified=verified, discrete_plan=plan,
                goals=list(goals.values()), visits=visits_seen, handoffs=handoffs,
                resource=observed, paired_samples=samples, lease_audit=ledger)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('case',type=Path)
    path = p.parse_args().case.resolve()
    result = audit(path)
    text = json.dumps(result,allow_nan=False,indent=2,default=lambda scalar: scalar.item())
    out = path.parent/'audit'/f'{path.name}.json'
    out.parent.mkdir(exist_ok=True)
    with out.open('x') as stream:
        stream.write(text+'\n')
    print(path.name, result['success_count'], result['passage_complete'], result['lease_verified'])
