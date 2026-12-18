"""Post-exit evidence of dynamic Waffle reservations. No control or planning inputs from truth."""
from bisect import bisect_left
from collections import Counter, defaultdict
from itertools import pairwise
import json
import csv
import numpy as np

from tools.exp02 import analyze as physical
from tools.exp03 import analyze as evidence
from tools.exp03.resource_leasing import ROBOTS, CLEAR_SAMPLES, MAX_CLEAR_GAP_S, bounds
from tools.exp05.maps_audit import read
from tools.tb_passage.audit import outside
from . import geometry, solver
from .explore_config import BODY, BUDGET, MAX_SAMPLE_AGE, PARK_CLEARANCE, VERSION, private_topic


SIDES = dict(xmin='west', ymin='south', xmax='east', ymax='north')
GAP = .30
POLICY = dict(max_pose_age_sim_s=MAX_SAMPLE_AGE, max_clear_gap_sim_s=MAX_CLEAR_GAP_S,
              required_clear_samples=CLEAR_SAMPLES, conservative_radius_m=BODY)


def no_reservation(case):
    if ((case/'exp08-launch.json').exists() or (case/'exp08-relay.jsonl').exists()
            or any(e['kind'].startswith('exp08_') for e in
                   physical.jsonl(case/'controller/allocation-events.jsonl'))):
        raise ValueError('Unexpected runtime reservation layer in C0')
    return dict(violations=[],strict_handoffs=0,clear_dispatches=0,solves=[],visits=[],waits=[],
                handoffs=[],changed_dispatches=0,mode='C0')


def relay_evidence(case,session,variant,window,goals):
    launch = read(case/'exp08-launch.json')
    remaps = [[f'{node}:/{r}/{topic}', private_topic(r,source)] for r in ROBOTS for node,topic,source in
              (('velocity_smoother','cmd_vel_smoothed','smoother'),('behavior_server','cmd_vel','behavior'))]
    if not (launch['revision']==VERSION and launch['session_id']==session
            and launch['coordination_variant']==variant and launch['remaps']==remaps
            and launch['a0_drive_topics']==[f'/{r}/cmd_vel' for r in ROBOTS]):
        raise ValueError('Unverified robot-side command remapping')
    counts = Counter()
    graph = set()
    motions,consumed = [],defaultdict(list)
    last = None
    for e in physical.jsonl(case/'exp08-relay.jsonl'):
        kind = e['kind']
        if (e['session_id']!=session or e['run_id']!=case.name
                or (last is None and (kind!='relay_start' or e['schema']!=VERSION))):
            raise ValueError('Wrong motion relay or case')
        counts[kind] += 1
        last = kind
        if kind=='graph' and e['ready'] and e['g']<=window['end']:
            r = e['robot']
            if '/exp08_relay' not in e['publishers'][f'/{r}/cmd_vel']:
                raise ValueError(f'{r}: wrong velocity writer')
            graph.add(r)
        elif kind=='motion' and e['allowed'] and window['start']<=e['g']<=window['end']:
            if e['uuid'] not in goals or goals[e['uuid']]['robot']!=e['robot']:
                raise ValueError('Permitted motion without a matching real navigation action')
            motions.append(e)
        elif kind=='driver_motion_consumed':
            consumed[e['robot']].append(e['driver_g'])
    if (last!='relay_end' or counts['relay_start']!=1 or counts['relay_end']!=1
            or counts['relay_fault'] or graph!=set(ROBOTS)):
        raise ValueError('Unqualified relay lifecycle or driver graph')
    return dict(counts=counts,verified_graph=sorted(graph),motions=motions,consumed=consumed)


def check_inputs(events):
    """Tie the graph to the actual C0-selected route and any existing Nav2 commitment."""
    decisions={e['decision_id']:e['observed_state_and_candidates']
               for e in events['traditional_real_decision']}
    intents={(e['decision_id'],e['robot']):e for e in events['exp08_intent']}
    receipts={(e['robot'],e['owner_token'],e['associated_request_uuid'],e['plan_g'])
              for e in events['plan_receipts']}
    for event in events['exp08_solve']:
        seq=event['decision_id']
        obs=decisions[seq]
        if obs['map_version'] != event['map_version']:
            raise ValueError('Reservation and candidate map versions differ')
        robots={r['id']:r for r in obs['robots']}
        for name,p in event['participants'].items():
            r=robots[name]
            if p['committed']:
                owner=(name,p['token'],p['uuid'],p['plan_g'])
                if (r['state']!='active' or r['action_uuid']!=p['uuid']
                        or r['task_token']!=p['token'] or r['target']!=p['target']
                        or p['source']!='actual_nav2_plan' or owner not in receipts):
                    raise ValueError('Solver used an unconfirmed Nav2 plan or owner')
            else:
                intent=intents[seq,name]
                if (r['state']!='idle' or p['source']!='F1_local_predecessors'
                        or p['route']!=intent['route'] or intent['map_version']!=obs['map_version']):
                    raise ValueError('Solver used an unconfirmed exploration intention')


def verify_solution(event,variant):
    """Validate real solver and graph order. Wall-budget misses never become a plan."""
    participants, plan = event['participants'],event['solution']
    box = bounds(event['bounds'])
    if (len(participants)<2 or not set(participants)<=set(ROBOTS)
            or plan['budget']!=BUDGET or plan['variant']!=variant
            or not set(event['changed_robots'])<=set(participants)):
        raise ValueError('Unregistered solver, peers or budget')
    for info in participants.values():
        if geometry.crossing_sides(box,info['route'])!=(info['entry_side'],info['exit_side']):
            raise ValueError('Claimed conflict has no reproducible route faces')
    # The original bounded solver is deterministic except for the elapsed time.
    # Recheck the exact paths with a disabled *offline* timing cutoff.
    replay = solver.solve(variant,participants,dict(BUDGET,wall_s=float('inf')))
    expected = json.loads(json.dumps(replay))
    if any(plan[k]!=expected[k] for k in ('graph','tasks','priority','committed','paths','expanded')):
        raise ValueError('Logged graph, search effort or solution is inconsistent')
    if plan['reason']=='wall_timeout':
        if plan['elapsed_wall_s']<=BUDGET['wall_s'] or plan['order'] or plan['sum_of_costs'] is not None:
            raise ValueError('Timed-out solver retained an executable order')
    elif (plan['elapsed_wall_s']>BUDGET['wall_s']
          or any(plan[k]!=expected[k] for k in ('order','sum_of_costs','reason'))):
        raise ValueError('Order differs from solver or exceeds the timing contract')
    if plan['order']:
        result = evidence.discrete_plan_evidence(dict(plan,algorithm=variant,horizon=BUDGET['horizon']),['shared'])
        if not result['valid_and_conflict_free'] or not result['reported_cost_matches']:
            raise ValueError('Invalid shared-vertex traversal')
    rejection = event['rejection']
    changed = [] if rejection else plan['order'][1:]
    if (event['changed_robots']!=changed or (not rejection and not plan['order'])
            or any(not (event['parking'][r]['known'] and event['parking'][r]['stationary']
                        and event['parking'][r]['minimum_separation_m']>=PARK_CLEARANCE)
                   for r in changed)):
        raise ValueError('Unsafe or unverified queue position')
    return dict(resource=event['resource'],bounds=event['bounds'],decision_id=event['decision_id'],
                rejection=rejection,parking=event['parking'],
                map_version=event['map_version'],g=event['sim'],order=plan['order'],reason=plan['reason'],
                changed_robots=event['changed_robots'],cost=plan['sum_of_costs'],expanded=plan['expanded'],
                elapsed_wall_s=plan['elapsed_wall_s'],committed=plan['committed'])


def action_proofs(events, report, session):
    """Combine allocator event, actual UUID and independent terminal evidence."""
    by_uuid = defaultdict(list)
    for e in events['commands']:
        by_uuid[e.get('robot'),e.get('token'),e.get('request_uuid')].append(e)
    result = {}
    for goal in report['task_goals']:
        action = evidence.native_action(goal,by_uuid,session)
        verified = (bool(goal['uuid']) and action['a0_request_registered']
                    and all(action[k] is not None for k in
                            ('request_g','response_g','raw_terminal_g','a0_response_ack_g','a0_terminal_ack_g'))
                    and not goal['terminal_evidence_disagreement']
                    and action['raw_terminal']==goal['observed_terminal'])
        result[goal['uuid']] = dict(action,robot=goal['robot'],token=goal['token'],verified=verified,
                                    observed_terminal=goal['observed_terminal'])
    return result


def crossing(series, model, robot, corners, grant, release_g, end, actions):
    """Require the actual oriented footprint to traverse both registered faces."""
    box = grant['bounds']
    trace = series[robot]
    facts = evidence.clearance_evidence(trace,grant['sim'],release_g,end,GAP)
    enter = facts['first_occupied_g']
    previous = bisect_left(trace[0],enter)-1 if enter is not None else -1
    before = trace[0][previous] if previous>=0 else None
    incoming = bool(before is not None and enter-before <= GAP and
                    outside(box,model[robot][before],corners,SIDES[grant['entry_side']]))
    outgoing = bool(facts['confirmed_clear_by_release'] and all(
        outside(box,model[robot][t],corners,SIDES[grant['exit_side']])
        for t in (facts['first_clear_g'],facts['confirmed_clear_g'])))
    entered_uuid = next((u for u,a in actions.items() if enter is not None and a['verified']
                         and a['response_g']<=enter<=a['raw_terminal_g']),None)
    crossed = bool(incoming and outgoing and entered_uuid and grant['entry_side']!=grant['exit_side'])
    return dict(facts,entered_from_start=incoming,left_on_target_side=outgoing,
                entry_uuid=entered_uuid,crossed=crossed)


def occupied(trace,start,stop):
    """Count observed body samples, never infer occupancy outside sampled time."""
    times,gap = trace
    return [t for t,d in zip(times,gap) if start<=t<=stop and d<=0]


def occupancy(series,owner,start,stop):
    """Oriented-body dwell and shared occupancy on contemporaneous model samples."""
    times, distances = series[owner]
    peers = [dict(zip(*trace)) for robot,trace in series.items() if robot!=owner]
    samples, gap, combined = [], [], []
    for t,d in zip(times,distances):
        if start<=t<=stop and all(t in peer for peer in peers):
            samples.append(t)
            gap.append(d)
            combined.append(max(d,min(peer[t] for peer in peers)))
    def duration(values):
        return physical.under_threshold(np.asarray(samples),np.asarray(values),0.,GAP)['duration_sim_s']
    return dict(samples=len(samples),occupied_s=duration(gap),cooccupied_s=duration(combined),
                cooccupied_samples=sum(x<=0 for x in combined))


def movement(relay,owner,lease,uuids,start,stop):
    forwarded = [m['g'] for m in relay['motions']
                 if m['robot']==owner and m['lease_id']==lease and m['uuid'] in uuids and start<=m['g']<=stop]
    if not forwarded:
        return False
    times = relay.get('measured_motion',relay['consumed']).get(owner,())
    return any(max(start,forwarded[0]-.01)<=g<=stop for g in times)


def measured_motion(case,window):
    """The first-motion relay ACK can predate a lease on an already moving robot."""
    rows = defaultdict(list)
    with (case/'drive_diagnostics.csv').open() as stream:
        for row in csv.DictReader(stream):
            g = float(row['driver_sim'])
            if (window['start']<=g<=window['end'] and float(row['target_x'])!=0.
                    and float(row['consumed_seq'])>0 and 0<=g-float(row['rx_sim'])<=.20):
                rows[row['robot']].append(g)
    return rows


def visit(grant, journal, model, series, corners, goals, relay, end):
    """Separate an online grant from a proven navigation handback."""
    owner, lease = grant['robot'],grant['lease_id']
    errors = []
    close = journal['release'] + journal['revoke']
    if len(close)>1:
        raise ValueError('Multiple resource closures')
    release = journal['release'][0] if journal['release'] else None
    stop = min(close[0]['sim'],end) if close else end
    if release and release['sim']>end:
        release = None
    rows = [e for group in journal.values() for e in group]
    if any(e['robot']!=owner or e['resource']!=grant['resource'] or e['bounds']!=grant['bounds']
           or e['journal_index'] < grant['journal_index'] for e in rows):
        raise ValueError('Unbound lease identity, owner or geometry')
    attached = {}
    for b in journal['bind']:
        action = goals.get(b['uuid'])
        if (not action or (action['robot'],action['token'])!=(owner,b['token']) or
                (not grant['committed'] and action['request_g']<grant['sim'])):
            raise ValueError('Lease does not belong to an actual Nav2 request')
        attached[b['uuid']] = action
    if len(journal['continue'])>1:
        errors.append('multiple_clearance_attempts')
    for e in journal['continue']:
        old = attached.get(e['predecessor_uuid'])
        if not old or not old['verified'] or old['token']==e['token'] or old['a0_terminal_ack_g']>e['sim']:
            errors.append('unclosed_previous_action')
    if grant['occupied_at_grant'] or any(evidence.sampled_state(series[r],grant['sim'],GAP) is True for r in ROBOTS):
        errors.append('grant_while_occupied')
    other = {r:occupied(trace,grant['sim'],stop) for r,trace in series.items() if r!=owner}
    if any(other.values()):
        errors.append('nonowner_entry')
    samples = None
    if release:
        target = attached.get(release['uuid'])
        if (not target or not target['verified'] or target['token']!=release['token']
                or not target['raw_terminal_g']<=release['terminal_g']<=release['sim']
                or target['a0_terminal_ack_g']>release['sim'] or not release['direction_ok']
                or target['raw_status']!=release['raw_status']):
            errors.append('invalid_terminal_or_ack')
        samples = evidence.release_samples(release,journal,POLICY,grant['bounds'],series[owner],GAP)
        if not samples['matching_fresh_clear_samples']:
            errors.append('invalid_online_handback')
        if len(journal['entry'])!=1 or journal['entry'][0]['uuid'] not in attached:
            errors.append('unproven_entry')
    actual = crossing(series,model,owner,corners,grant,release['sim'] if release else None,end,attached)
    if release and (actual['occupied_at_release'] is True or
                    any(state is True for state in samples['independent_occupied_at_sample_odom_g'])):
        errors.append('handback_while_occupied')
    if journal['revoke'] and (journal['entry'] or occupied(series[owner],grant['sim'],stop)):
        errors.append('revoked_after_entry')
    moved = movement(relay,owner,lease,attached,grant['sim'],stop)
    online_entry = journal['entry'][0] if journal['entry'] else None
    strict = bool(release and online_entry and online_entry['uuid'] in attached
                  and moved and actual['crossed'] and not errors)
    return dict(resource=grant['resource'],lease_id=lease,robot=owner,grant_g=grant['sim'],
                predecessor_lease_id=grant['predecessor_lease_id'],committed=grant['committed'],
                grant_index=grant['journal_index'], release_index=release['journal_index'] if release else None,
                release_g=release['sim'] if release else None, revoked=bool(journal['revoke']),
                uuids=list(attached),actions=attached, start_side=grant['entry_side'],end_side=grant['exit_side'],
                online_entry_g=online_entry['sim'] if online_entry else None,online_clearance=samples,
                motion_consumed=moved,other_occupancy=other,continuations=len(journal['continue']),
                occupancy=occupancy(series,owner,grant['sim'],stop),
                observed_end_g=stop,retained_at_end=not close or close[0]['sim']>end,
                strict=strict,violations=errors,**actual)


def waits(events,end):
    finished = {(e['robot'],e['token']):e for e in events['exp08_wait_end']}
    rows = []
    for e in events['exp08_wait']:
        close = finished.pop((e['robot'],e['token']))
        if close['resource']!=e['resource'] or close['sim']<e['sim']:
            raise ValueError('Wait identity or chronology mismatch')
        rows.append(dict(resource=e['resource'],robot=e['robot'],holder=e['holder'],reason=e['reason'],
                         token=e['token'],start_g=e['sim'],end_g=min(end,close['sim']),
                         original_outcome=close['outcome'],end_reason=close.get('reason'),
                         wait_s=min(end,close['sim'])-e['sim'],
                         outcome=close['outcome'] if close['sim']<=end and close['reason'] not in
                         ('dispatch_window_closed','stop_before_dispatch') else 'censored'))
    if finished:
        raise ValueError('Unlinked wait closure')
    return rows


def handoffs(visits, waiting, solves, series, end):
    """Credit only two physical passages linked by a grant change and a real wait."""
    rows = []
    prior = {v['lease_id']:v for v in visits}
    for right in visits:
        left_id = right['predecessor_lease_id']
        if left_id is None:
            continue
        left = prior[left_id]
        if left['resource'] != right['resource'] or left['robot']==right['robot']:
            raise ValueError('Handoff resource or owner mismatch')
        match = next((w for w in waiting if w['resource']==right['resource'] and w['robot']==right['robot']
                      and w['holder']==left['robot'] and w['outcome']=='granted'),None)
        solved = next((s for s in solves if s['resource']==right['resource']),None)
        released = (left['release_g'] is not None and left['release_index']<right['grant_index']
                    and left['release_g']<=right['grant_g'])
        if not released and not left['revoked']:
            raise ValueError('New owner granted before predecessors cleared')
        changed = bool(solved and right['robot'] in solved['changed_robots'] and match
                       and match['wait_s']>0 and match['start_g']<=left['observed_end_g'])
        outside_while_waiting = bool(match and not occupied(series[right['resource']][right['robot']],
                                                            match['start_g'],right['grant_g']))
        strict = bool(released and changed and outside_while_waiting and left['strict'] and right['strict']
                      and left['confirmed_clear_g']<=right['grant_g']<=right['first_occupied_g']<=end)
        rows.append(dict(resource=right['resource'], predecessor=left_id, successor=right['lease_id'],
                         prior_clear_before_grant=released, changed_dispatch=changed,
                         waited_outside=outside_while_waiting, strict=strict))
    return rows


def evaluate(case, ready, window, report, events, model):
    session = ready['network']['session_id']
    variant = ready['exp05_maps']['coordination_variant']
    end = window['end']
    goals = action_proofs(events,report,session)
    relay = relay_evidence(case,session,variant,window,goals)
    check_inputs(events)
    if events['exp08_grant']:
        relay['measured_motion']=measured_motion(case,window)
    solves = [verify_solution(e,variant) for e in events['exp08_solve']]
    resources = {s['resource']:s for s in solves}
    if len(resources)!=len(solves):
        raise ValueError('Duplicate dynamic conflict identity')
    series = evidence.footprint_series([dict(id=rid,bounds=s['bounds'])
                                       for rid,s in resources.items()],model,report['body_footprint_corners_m'])
    groups = defaultdict(lambda:defaultdict(list))
    for kind in ('grant','bind','entry','terminal','clear','release','revoke','continue','retained'):
        for e in events['exp08_'+kind]:
            groups[e['lease_id']][kind].append(e)
    visits = []
    for journal in groups.values():
        grant, = journal['grant']
        plan = resources[grant['resource']]
        if plan['rejection'] or grant['bounds']!=plan['bounds'] or grant['robot'] not in plan['order']:
            raise ValueError('Unsolved or geometrically inconsistent authorization')
        visits.append(visit(grant,journal,model,series[grant['resource']],report['body_footprint_corners_m'],
                            goals,relay,end))
    violations = [e for e in events['exp08_violation']]
    violations += [dict(lease_id=v['lease_id'],kind=reason) for v in visits for reason in v['violations']]
    for rid,plan in resources.items():
        group = [v for v in visits if v['resource']==rid]
        if [v['robot'] for v in group] != plan['order'][:len(group)]:
            violations.append(dict(kind='wrong_dispatch_order',resource=rid))
        for a,b in pairwise(group):
            if a['observed_end_g']>b['grant_g']:
                violations.append(dict(kind='multiple_owners',resource=rid))
    waiting = waits(events,end)
    results = handoffs(visits,waiting,solves,series,end)
    closed, = events['exp08_closed']
    outstanding = {lease for lease,events_for_lease in groups.items()
                   if not events_for_lease['release'] and not events_for_lease['revoke']}
    if outstanding != set(closed['retained_leases']):
        violations.append(dict(kind='unaccounted_lease_at_shutdown'))
    for w in waiting:
        if occupied(series[w['resource']][w['robot']],w['start_g'],w['end_g']):
            violations.append(dict(kind='entry_while_queued',robot=w['robot'],resource=w['resource']))
    intents = events['exp08_intent']
    selected = {(e['robot'],e['decision_id']):e['token'] for e in events['goal_reserved']}
    requested = {(a['robot'],a['token']) for a in goals.values()}
    interference = {e['decision_id'] for e in events['exp08_interference']}
    interference.update(e['decision_id'] for e in intents if e['disposition']!='dispatch')
    direct = [e for e in intents if e['decision_id'] not in interference and not e.get('resource')
              and e['disposition']=='dispatch'
              and (e['robot'],selected.get((e['robot'],e['decision_id']))) in requested]
    relay.pop('measured_motion',None)
    return dict(mode=variant,violations=violations,relay=relay,solves=solves,visits=visits,waits=waiting,
                handoffs=results,strict_handoffs=sum(h['strict'] for h in results),
                clear_dispatches=len(direct),changed_dispatches=len(waiting),
                retained_leases=closed['retained_leases'],intent_counts=Counter(e['disposition'] for e in intents),
                blocked=events['exp08_blocked'],interference=events['exp08_interference'],
                dependencies=events['exp08_dependencies'])
