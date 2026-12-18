#!/usr/bin/env python3
"""Audit C1 and C2 leases against EXP-02 Nav2 and Gazebo witnesses after runner closure.

Use --run BATCH/CASE, optional repeated --reference or --descriptive-reference
BATCH/CASE, --calibration, and --output NEW_DIR. References use the archived
EXP-02 summary when available.
Without a calibrated contact stream, the geometry and lease audit still runs.
Only report artifacts are written. G times are Gazebo simulation seconds.
C1 keeps exp03-c1-analysis-v1 and the c1 ledger. C2 uses the corresponding
exp03-c2-analysis-v1 and c2 keys with the same evidence fields.
"""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from itertools import combinations, pairwise
import json
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from urllib.parse import quote

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from tools.exp02 import analyze as exp02
from tools.exp02 import s07_delay_analysis as s07
from tools.exp03.cbs import _first_conflict
from tools.exp03.planning import _distances_to_goal
from tools.exp03.resource_leasing import load_profile


ROBOTS = ('tb1', 'tb2', 'tb3')
CLOSED = {'QUALIFIED_WINDOW', 'STOPPED_WITH_CLOSURE', 'UNQUALIFIED_PRESERVED'}
PREFIX = 'exp03_resource_'
RECOVERY_PREFIX = 'exp03_recovery_'
FAULT_PREFIX = 'exp03_recovery_fault_'
SCOPES = ('monitored', 'native')
VARIANTS = {'C1', 'C2'}
COMMON_LEASE_SOURCES = ('tools/exp03/resource_bootstrap.py', 'tools/exp03/resource_leasing.py')


def write_json(path, value):
    def scalar(item):
        if isinstance(item, np.generic):
            return item.item()
        raise TypeError(f'Unsupported JSON evidence type {type(item).__name__}')
    path.write_text(json.dumps(value, indent=2, allow_nan=False, default=scalar) + '\n')


def original_closure(run):
    states = [r for r in exp02.jsonl(run.parent / 'execution.jsonl') if r.get('slot') == run.name]
    if not states or states[-1]['state'] not in CLOSED:
        raise ValueError(f'{run}: no original runner closure; wait for a final execution state')
    return states[-1]


def auxiliary_evidence(path, run, ready, closure):
    if path is None:
        return None
    data = exp02.read_json(path)
    if data.get('schema') != 'exp02-optional-cli-audit-v1':
        raise ValueError(f'{path}: expected exp02-optional-cli-audit-v1')
    matching = [r for r in data['cases'] if (REPO / r['case']).resolve() == run.resolve()]
    if not matching:
        return None
    row, = matching
    auxiliary = row['auxiliary']
    if auxiliary['applies_to_original_status'] is not False:
        raise ValueError(f'{path}: auxiliary audit attempted to change original status')
    if row.get('error') and auxiliary['pass_'] is False:
        return dict(source=str(path.resolve()), evidence=auxiliary,
                    error=row['error'], applies_to_original_status=False)
    if (row['original']['closure'] != closure or
            row['archived_scan']['session_id'] != ready['network']['session_id']):
        raise ValueError(f'{path}: auxiliary evidence identity mismatch for {run}')
    return dict(source=str(path.resolve()), evidence=auxiliary,
                applies_to_original_status=False)


def recorder_error(run, run_result):
    log = run / 'bag.log'
    if run_result.get('error') and log.is_file():
        with log.open(errors='replace') as stream:
            for i, line in enumerate(stream, 1):
                if 'SQLite error (5): database is locked' in line:
                    return dict(path=str(log.resolve()), line=i, error=line.strip())
    return None


def coordination_variant(order, ready):
    variant = ready.get('exp03', {}).get('variant')
    if variant is not None and variant not in VARIANTS:
        raise ValueError(f'Unsupported EXP-03 coordination variant {variant}')
    if variant == 'C2' and order.get('exp03_discrete_plan', {}).get('algorithm') != 'conflict-based-search':
        raise ValueError('Sealed C2 workorder must declare the conflict-based-search algorithm')
    return variant


def discrete_plan_evidence(plan, resources):
    """Check the recorded toy-graph paths and a shortest-path joint cost lower bound."""
    if not plan:
        return None
    graph, tasks, paths = (plan[k] for k in ('graph', 'tasks', 'paths'))
    horizon = plan.get('horizon', plan.get('limits', {}).get('horizon'))
    valid = paths.keys() == tasks.keys() and all(
        path and (path[0], path[-1]) == tuple(tasks[goal_id]) and path[-1] not in path[:-1]
        and (horizon is None or len(path) - 1 <= horizon)
        and all(b == a or b in graph[a] for a, b in pairwise(path)) for goal_id, path in paths.items())
    conflict = _first_conflict(tuple(tuple(path) for path in paths.values())) if valid else None
    incoming = {vertex: [] for vertex in graph}
    for source, targets in graph.items():
        for target in targets:
            incoming[target].append(source)
    distances, unique_paths = {}, []
    for goal_id, (start, goal) in tasks.items():
        reverse = _distances_to_goal(incoming, goal)
        if start not in reverse:
            continue
        distances[goal_id] = reverse[start]
        path = [start]
        while path[-1] != goal:
            options = [v for v in graph[path[-1]] if reverse.get(v) == reverse[path[-1]] - 1]
            if len(options) != 1:
                break
            path.append(options[0])
        if path[-1] == goal:
            unique_paths.append(tuple(path))
    unique_conflict = _first_conflict(tuple(unique_paths)) if len(unique_paths) == len(tasks) else None
    bound = sum(distances.values()) + bool(unique_conflict) if len(distances) == len(tasks) else None
    cost = sum(len(path) - 1 for path in paths.values()) if valid else None
    declared_matches = 'sum_of_costs' not in plan or plan['sum_of_costs'] == cost
    order = {}
    for resource in resources:
        steps = [(path.index(resource), goal_id) for goal_id, path in paths.items() if resource in path]
        if steps:
            order[resource] = [dict(goal_id=goal_id, discrete_step=step) for step, goal_id in sorted(steps)]
    return dict(algorithm=plan['algorithm'], declared_reason=plan['reason'],
                horizon=horizon,
                individually_shortest_costs=distances, individual_shortest_paths_conflict=unique_conflict,
                cost_lower_bound=bound, recomputed_cost=cost, reported_cost_matches=declared_matches,
                valid_and_conflict_free=bool(valid and conflict is None),
                optimum_verified=bool(valid and conflict is None and declared_matches and cost == bound),
                discrete_resource_order=order)


def lease_ledger(arm):
    return arm.get(arm['arm'].lower(), {})


def physical_resource_order(ledger):
    result = {}
    for rid, spec in ledger['profile'].items():
        grants = [dict(goal_id=l['grant']['goal_id'], robot=l['owner'], grant_g=event_g(l['grant']),
                       first_footprint_occupancy_g=l['footprint']['first_occupied_g'],
                       footprint_clear_confirmed_g=l['footprint']['confirmed_clear_g'],
                       release_g=event_g(l['release']) if l['release'] else None,
                       release_verified=l['verdict'] == 'confirmed_clear_before_release')
                  for l in ledger['leases'] if l['resource'] == rid]
        physical = sorted((l for l in grants if l['first_footprint_occupancy_g'] is not None),
                          key=lambda l: l['first_footprint_occupancy_g'])
        result[rid] = dict(registered_goal_order=[chain[0] for chain in spec['goal_chains']],
                           observed_grants=grants, observed_footprint_order=physical)
    return result


def load_arm(run, options, *, primary=False):
    closure = original_closure(run)
    batch, case = run.parent, run.name
    order_path = batch / 'workorders' / f'{case}.json'
    ready_path = batch / 'ready' / f'{case}.json'
    archived = batch / f'analysis-{case}' / 'summary.json'
    order, ready = (exp02.read_json(p) for p in (order_path, ready_path))
    if not order or not ready:
        raise ValueError(f'{run}: original workorder and READY are required')
    variant = coordination_variant(order, ready)
    if primary and variant is None:
        raise ValueError(f'{ready_path}: expected sealed C1 or C2 variant')
    if (REPO / ready['case_relative_phase']).resolve() != run.resolve():
        raise ValueError(f'{ready_path}: mismatched physical case')
    ready_order = ready.get('exp02', {}).get('workorder')
    if ready_order and (REPO / ready_order).resolve() != order_path.resolve():
        raise ValueError(f'{ready_path}: mismatched sealed workorder path')
    window = order['window_g'] if 'window_g' in order else [order['start_g'], order['end_g']]
    params = SimpleNamespace(workorder=None, observer=None, native=None, wait_trace=None,
                             calibration=options.calibration, clock_max_age=.5, model_gap=.30,
                             contact_gap=.25, contact_merge_gap=.15, native_gap=.010,
                             native_merge_gap=.005, footprint_risk=.05,
                             plan_max_age=2.0, plan_endpoint_tolerance=.50)
    if variant is None and archived.is_file():
        summary, model = exp02.read_json(archived), None
        exp02_source = str(archived.resolve())
    else:
        summary, model, _, _, _ = exp02.load_case(run, params)
        exp02_source = None
    if (summary['schema'], summary['case_id'], summary['scenario_id'], summary['window_g'],
            summary['runner_closure']) != ('exp02-analysis-v1', case, order['scenario_id'], window, closure):
        raise ValueError(f'{run}: EXP-02 case, scenario, window or closure differs from originals')
    auxiliary = next((audit for path in options.auxiliary_audit
                      if (audit := auxiliary_evidence(path, run, ready, closure))), None)
    optional_goal = order.get('resource_recovery', {}).get('goal_id')
    ordinary_goals = [g for g in summary['task_goals'] if g['goal_id'] != optional_goal or optional_goal is None]
    result = dict(case_id=case, arm=variant or 'EXP-02 reference',
                  run_directory=str(run.resolve()), workorder=str(order_path.resolve()),
                  ready=str(ready_path.resolve()), exp02_summary=exp02_source,
                  scene=str((REPO / ready['scene_relative_phase']).resolve()),
                  observer=str((batch / 'observe' / f'{case}.jsonl').resolve()),
                  map_binding={key: ready.get(key) for key in ('world_sha256', 'common_start_xy_yaw', 'fixed_seeds')},
                  sealed_resource_profile=order.get('resource_leasing'),
                  sealed_recovery_profile=order.get('resource_recovery'),
                  sealed_recovery_fault=order.get('resource_recovery_fault'),
                  sealed_motion_profile=order.get('motion_holds'),
                  sealed_discrete_plan=order.get('exp03_discrete_plan'),
                  discrete_plan_audit=discrete_plan_evidence(order.get('exp03_discrete_plan'),
                                                            [r['id'] for r in order.get('resources', ())]),
                  recorded_source_bindings=ready.get('exp02', {}).get('source_bindings'),
                  exp02_source_files=summary['files'], scenario=order['scenario_id'], window_g=window,
                  analysis_parameters=summary['analysis_parameters'],
                  observer_alignment=summary['alignment'], run_result=summary['run_result'],
                  recorder_error=recorder_error(run, summary['run_result']),
                  original=dict(closure=closure, qualification=summary['qualification']),
                  auxiliary=auxiliary,
                  contact=s07.contact_scope(summary), goals=summary['task_goals'],
                  original_fixed_goal_count=len(ordinary_goals),
                  original_fixed_goal_outcome_counts=dict(Counter(g['outcome'] for g in ordinary_goals)),
                  contact_calibration=summary['calibration'],
                  native_primary={k: summary['native_contact'].get(k) for k in (
                      'path', 'witness', 'startup_topic', 'stamp_trace', 'retained_pair_records_in_window')},
                  outcome_counts=summary['task_outcome_counts'], resources=summary['resource_evidence'],
                  exp02_waiting={key: summary['waiting'].get(key) for key in (
                      'resource_wait_duration_sim_s', 'deadlock_count', 'livelock_count')},
                  pair_proximity={key: {k: row.get(k) for k in (
                      'minimum_base_clearance_m', 'minimum_center_distance_m', 'model_coverage')}
                      for key, row in summary['pair_proximity'].items()})
    result['motion_holds'], result['motion_relay'] = motion_evidence(run, order, ready, summary)
    if variant is None:
        result['historical_goal_occupancy'] = historical_goal_occupancy(summary)
    if primary and options.auxiliary_native is not None:
        path = options.auxiliary_native
        if path.resolve() == (batch / 'observe' / f'{case}.native.jsonl').resolve() or not path.is_file():
            raise ValueError('--auxiliary-native needs a separate recorded native stream')
        witness = exp02.native_contact_summary(path, *window, ROBOTS, summary['calibration'],
                                                params.native_merge_gap, params.native_gap)
        if not witness['closed_witness']:
            raise ValueError(f'{path}: supplemental native stream needs a finalized native_end')
        expected_world = ready['exp02']['native_world']
        if witness.get('startup_topic', {}).get('world') != expected_world:
            raise ValueError(f'{path}: supplemental native world does not match sealed READY')
        observed = all(summary['qualification'][key] for key in (
            'original_post_exit_qualified', 'autonomy_started', 'full_window_clock',
            'observer_closed', 'paired_model_coverage'))
        result['auxiliary_native'] = dict(applies_to_original_status=False, evidence=witness,
                                          eligible_for_supplemental_observation=observed and
                                          witness['eligible_for_native_stream_comparison'])
    if variant is not None:
        path = run / 'controller/allocation-events.jsonl'
        physical = footprint_series(order.get('resources', ()), model, summary['body_footprint_corners_m'])
        ledger = audit_leases(order, summary['task_goals'], exp02.jsonl(path), physical, window,
                              params.model_gap, result['motion_holds'], ready['network']['session_id'])
        ledger['journal_path'] = str(path.resolve())
        result[variant.lower()] = ledger
        result['physical_resource_order'] = physical_resource_order(ledger)
    return result, order, ready


def historical_goal_occupancy(summary):
    """Relate archived footprint intervals to accepted goals, with window censoring."""
    result = []
    for rid, resource in summary['resource_evidence'].items():
        for goal in summary['task_goals']:
            robot, accepted, terminal = goal['robot'], goal['accepted_g'], goal['terminal_g']
            occupied = resource['base_in_region'].get(robot)
            if occupied is None or accepted is None or robot not in resource['nominal_participants']:
                continue
            coverage = summary['robot_motion'][robot]['model_coverage']
            first_frame, last_frame = coverage['first_g'], coverage['last_g']
            lo = max(summary['window_g'][0], accepted)
            hi = min(summary['window_g'][1], terminal) if terminal is not None else summary['window_g'][1]
            intervals = occupied['intervals_g']
            isolated = occupied['isolated_samples_g']
            overlaps = [(a, b) for a, b in intervals if max(lo, a) < min(hi, b)]
            covered_terminal = (terminal is not None and first_frame is not None
                                and first_frame <= terminal <= last_frame
                                and not any(a < terminal < b for a, b in coverage['missing_intervals_g']))
            during_terminal = (any(a <= terminal <= b for a, b in intervals) or terminal in isolated
                               if covered_terminal else None)
            last_episode_end = max((b for _, b in overlaps), default=None)
            clear_before_last_frame = (last_episode_end is not None and last_frame is not None
                and last_episode_end < min(last_frame, hi) and
                not any(a < min(last_frame, hi) and b > last_episode_end
                        for a, b in coverage['missing_intervals_g']) and
                not any(last_episode_end < g <= hi for g in isolated))
            if overlaps or during_terminal:
                result.append(dict(resource=rid, robot=robot, goal_id=goal['goal_id'], uuid=goal['uuid'],
                                   terminal_g=terminal, outcome=goal['outcome'],
                                   estimated_occupied_at_terminal=during_terminal,
                                   last_estimated_clear_g=last_episode_end if clear_before_last_frame else None))
    return result


def motion_evidence(run, order, ready, summary):
    profile = order.get('motion_holds')
    if profile is None:
        return [], None
    holds = profile['holds']
    path = run / 'motion-hold.jsonl'
    launch_path = run / 'motion-hold-launch.json'
    rows = list(exp02.jsonl(path))
    launch = exp02.read_json(launch_path)
    session = ready['network']['session_id']
    if any(row.get('session_id') != session for row in rows) or (launch and launch['session_id'] != session):
        raise ValueError(f'{path}: motion-hold session differs from case')
    graph = s07.graph_evidence(rows, profile['robots'], *summary['window_g'])
    profile_matches = (bool(launch) and launch['version'] == profile['version']
                       and launch['robots'] == profile['robots']
                       and sorted(launch['holds']) == sorted({h['robot'] for h in holds})
                       and ready.get('exp02', {}).get('motion_hold_profile') == profile)
    relay = dict(launch_path=str(launch_path.resolve()), journal_path=str(path.resolve()),
                 profile_matches=profile_matches, launch=launch, **graph,
                 verified=profile_matches and graph['relay_closed'] and not graph['fault_events']
                 and all(graph['ready_through_window'].values()))
    result = []
    for hold in holds:
        front = s07.goal(summary, hold['robot'], hold['goal_id'])
        resource = summary['resource_evidence'].get(hold['resource'], {})
        peers = set(resource.get('nominal_participants', ())) - {hold['robot']}
        rear = next((g for g in summary['task_goals'] if g['robot'] in peers
                     and g['release_g'] >= front['release_g']), None) if front['release_g'] is not None else None
        crossing = s07.crossing(summary, hold, front, rear) if rear else {
            'front_entry_g': None, 'front_clear_g': None, 'rear_entry_g': None}
        for key in ('front_entry_g', 'front_clear_g', 'rear_entry_g'):
            if crossing[key] is not None:
                crossing[key] = float(crossing[key])
        evidence = s07.hold_evidence(rows, hold, run / 'drive_diagnostics.csv', front, crossing)
        result.append(dict(profile=hold, waveform_path=str(path.resolve()), crossing=crossing, **evidence))
    return result, relay


def motion_timeline(arms):
    """Compare actual hold, footprint, lease and action times on the same G axis."""
    scenarios = {(row['profile']['resource'], row['profile']['robot'], row['profile']['goal_id'])
                 for arm in arms for row in arm['motion_holds']}
    result = []
    for resource, robot, goal_id in sorted(scenarios):
        for arm in arms:
            if arm['sealed_motion_profile'] is None:
                continue
            goals = arm['goals']
            front = next((g for g in goals if g['robot'] == robot and g['goal_id'] == goal_id), None)
            peers = set(arm['resources'].get(resource, {}).get('nominal_participants', ())) - {robot}
            rear = next((g for g in goals if g['robot'] in peers and g['release_g'] >= front['release_g']),
                        None) if front else None
            if not front or not rear:
                continue
            crossing = s07.crossing(dict(qualification=arm['original']['qualification'],
                                         pair_proximity=arm['pair_proximity'],
                                         resource_evidence=arm['resources'], window_g=arm['window_g']),
                                    dict(resource=resource), front, rear)
            hold = next((h for h in arm['motion_holds'] if h['profile']['resource'] == resource
                         and h['profile']['robot'] == robot and h['profile']['goal_id'] == goal_id), None)
            hold_end = hold['end']['sim_ns'] / exp02.NANO if hold and hold['end'] else None
            leases = lease_ledger(arm).get('leases', ())

            def lease_for(g):
                return next((l for l in leases if l['resource'] == resource and any(
                    b['accepted'] and same_task(b['binding'], g) for b in l['bound_goals'])), None)

            owner, follower = lease_for(front), lease_for(rear)
            observed = arm['resources'].get(resource, {}).get('base_in_region', {}).get(robot, {})
            periods = [(float(lo), float(hi)) for lo, hi in observed.get('intervals_g', ())
                       if front['accepted_g'] is not None and hi > front['accepted_g']]
            pair = '/'.join(sorted((robot, rear['robot'])))
            last_pose = arm['pair_proximity'].get(pair, {}).get('model_coverage', {}).get('last_g')
            clear = (periods[-1][1] if periods and crossing['paired_pose_coverage'] and last_pose is not None
                     and periods[-1][1] < last_pose
                     and not any(g > periods[-1][1] for g in observed.get('isolated_samples_g', ())) else None)
            entry = crossing['rear_entry_g']
            result.append(dict(case_id=arm['case_id'], resource=resource, front_uuid=front['uuid'],
                               rear_uuid=rear['uuid'], hold_end_g=hold_end,
                               relay_verified=arm['motion_relay']['verified'],
                               hold_independently_verified=hold['verified'] if hold else None,
                               paired_pose_coverage=crossing['paired_pose_coverage'],
                               front_first_footprint_exit_g=crossing['front_clear_g'],
                               front_footprint_clear_g=clear,
                               front_last_footprint_reentry_g=periods[-1][0] if len(periods) > 1 else None,
                               front_lease_release_g=event_g(owner['release'])
                               if owner and owner['release'] else None,
                               rear_grant_g=event_g(follower['grant']) if follower else None,
                               rear_request_g=rear['request_g'], rear_footprint_entry_g=entry,
                               shared_footprint_s=crossing['overlap_s'],
                               clearance_after_hold_end_s=clear - hold_end
                               if clear is not None and hold_end is not None else None,
                               rear_entry_minus_front_clear_s=entry - clear
                               if clear is not None and entry is not None else None))
    return result


def footprint_series(resources, model, corners):
    """Signed clearance of the oriented base collision box on independent frames."""
    if corners is None:
        return {}
    series = {}
    for resource in resources:
        x0, y0, x1, y1 = resource['bounds']
        polygon = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        series[resource['id']] = {}
        for robot, poses in model.items():
            times = sorted(poses)
            if times:
                polygons = exp02.poly_batch(np.array([poses[g] for g in times]), np.array(corners))
                series[resource['id']][robot] = (times, exp02.signed_clearance(polygons, polygon).tolist())
    return series


def sampled_state(series, g, gap):
    """Require agreement on both sides of G, or a sample at G."""
    times, distances = series
    if g is None:
        return None
    i = bisect_left(times, g)
    if i < len(times) and times[i] == g:
        return distances[i] <= 0
    if i == 0 or i == len(times) or times[i] - times[i - 1] > gap:
        return None
    states = distances[i - 1] <= 0, distances[i] <= 0
    return states[0] if states[0] == states[1] else None


def paired_footprints(physical):
    result = {}
    for rid, robots in physical.items():
        result[rid] = {}
        for a, b in combinations(sorted(robots), 2):
            ta, da = robots[a]
            tb, db = robots[b]
            shared, ia, ib = np.intersect1d(ta, tb, assume_unique=True, return_indices=True)
            cooccupied = shared[(np.array(da)[ia] <= 0) & (np.array(db)[ib] <= 0)]
            result[rid][f'{a}/{b}'] = dict(
                paired_samples=len(shared), simultaneous_occupied_samples=len(cooccupied),
                first_simultaneous_occupied_g=float(cooccupied[0]) if len(cooccupied) else None,
                last_simultaneous_occupied_g=float(cooccupied[-1]) if len(cooccupied) else None)
    return result


def clearance_evidence(series, grant_g, release_g, end_g, gap):
    """Use sampled entry and two consecutive clear frames after the latest occupancy."""
    times, distances = series
    stop = release_g if release_g is not None else end_g
    left = bisect_left(times, grant_g)
    right = bisect_right(times, stop)
    occupied = [i for i in range(left, right) if distances[i] <= 0]
    if not occupied:
        return dict(first_occupied_g=None, last_occupied_g=None, first_clear_g=None,
                    confirmed_clear_g=None, confirmed_clear_by_release=None,
                    occupied_at_release=sampled_state(series, release_g, gap))
    last = occupied[-1]
    clear = last + 2
    if clear < len(times) and all(times[i + 1] - times[i] <= gap for i in (last, last + 1)):
        first_clear, confirmed = times[last + 1], times[clear]
    else:
        first_clear, confirmed = None, None
    # An unobserved segment following the confirming pair can hide a re-entry.
    if confirmed is not None and confirmed <= stop:
        covered = all(b - a <= gap for a, b in zip(times[clear:right], times[clear + 1:right]))
        covered &= stop - times[right - 1] <= gap
    else:
        covered = False
    return dict(first_occupied_g=times[occupied[0]], last_occupied_g=times[last],
                first_clear_g=first_clear, confirmed_clear_g=confirmed,
                confirmed_clear_by_release=(covered if release_g is not None else None),
                occupied_at_release=sampled_state(series, release_g, gap))


def claimed_resources(order):
    profile = load_profile(order)
    return {key: dict(bounds=list(value.bounds), goal_chains=[list(chain) for chain in value.chains])
            for key, value in profile.resources.items()}


def event_g(row):
    return row['sim']


def same_task(row, goal):
    return bool(goal and goal['uuid'] and goal['token'] is not None and
                row.get('goal_id') == goal['goal_id'] and row.get('robot') == goal['robot']
                and row.get('token') == goal['token'] and row.get('uuid') == goal['uuid'])


def native_action(row, action_rows, session_id):
    keys = row['robot'], row['token'], row['uuid']
    records = action_rows[keys]
    respond = next((r for r in records if r['kind'] == 'rl_actual_nav2_goal_response'
                    and r.get('accepted') is True and r.get('accepted_uuid') == row['uuid']), None)
    ack = next((r for r in records if r['kind'] == 'a0_safety_ack'
                and r.get('original_kind') == 'rl_actual_nav2_goal_request'
                and r.get('not_dispatched') is False and r.get('safety_ack', {}).get('registered') is True), None)
    def observed_ack(role):
        return next((r for r in records if r['kind'] == 'a0_safety_ack'
                     and r.get('original_kind') == f'rl_actual_nav2_goal_{role}'
                     and r.get('not_dispatched') is False
                     and (detail := r.get('safety_ack', {})).get('event_observed') is True
                     and detail.get('ok') is True and detail.get('kind') == role
                     and detail.get('uuid') == row['uuid'] and detail.get('token') == row['token']
                     and detail.get('robot') == int(row['robot'][2:])
                     and (session_id is None or detail.get('session_id') == session_id)), None)
    response_ack, terminal_ack = observed_ack('response'), observed_ack('result')
    request = next((r for r in records if r['kind'] == 'rl_actual_nav2_goal_request'), None)
    terminal = next((r for r in records if r['kind'] == 'rl_actual_nav2_goal_result'
                     and exp02.STATUS.get(r.get('raw_status')) in exp02.TERMINAL), None)
    return dict(request_g=event_g(request) if request else None, response_g=event_g(respond) if respond else None,
                a0_request_registered=ack is not None, raw_terminal_g=event_g(terminal) if terminal else None,
                raw_status=terminal['raw_status'] if terminal else None,
                raw_terminal=exp02.STATUS[terminal['raw_status']] if terminal else None,
                a0_response_ack_g=event_g(response_ack) if response_ack else None,
                a0_terminal_ack_g=event_g(terminal_ack) if terminal_ack else None)


def release_samples(release, events, policy, bounds, series, gap):
    if release is None or not policy:
        return None
    clear = release.get('clear_samples') or []
    entry = release.get('entry')
    terminal_g = release.get('terminal_g')
    max_age, max_gap = policy['max_pose_age_sim_s'], policy['max_clear_gap_sim_s']
    required, radius = policy['required_clear_samples'], policy['conservative_radius_m']
    xmin, ymin, xmax, ymax = bounds

    def distance(s):
        x, y = s['xy']
        return math.hypot(max(xmin - x, x - xmax, 0), max(ymin - y, y - ymax, 0)) - radius

    logged = [r for r in events['clear'] if r['journal_index'] < release['journal_index']
              and r.get('uuid') == release.get('uuid')]
    identified = len(logged) >= required and [r['sample'] for r in logged[-required:]] == clear
    entry_ok = bool(entry and entry['footprint_gap_m'] <= 0
                    and release['robot'] in entry['occupied_by']
                    and math.isclose(distance(entry), entry['footprint_gap_m'], abs_tol=1e-8)
                    and any(r.get('sample') == entry and r['journal_index'] < release['journal_index']
                            for r in events['entry']))
    ordered_fresh_clear = (identified and len(clear) == required and entry_ok and terminal_g is not None
                           and all(
                               row['clear_count'] == i + 1
                               and max(entry['odom_g'], terminal_g) < s['odom_g']
                               and -1e-8 <= event_g(row) - s['odom_g'] <= max_age + 1e-8
                               and -1e-8 <= event_g(row) - s['generated_g'] <= max_age + 1e-8
                               and s['footprint_gap_m'] > 0 and s['occupied_by'] == []
                               and math.isclose(distance(s), s['footprint_gap_m'], abs_tol=1e-8)
                               for i, (row, s) in enumerate(zip(logged[-required:], clear)))
                           and all(b['peer_sequence'] == a['peer_sequence'] + 1
                                   and 0 < b['odom_g'] - a['odom_g'] <= max_gap + 1e-8
                                   for a, b in zip(clear, clear[1:]))
                           and -1e-8 <= event_g(release) - clear[-1]['odom_g'] <= max_age + 1e-8)
    return dict(entry_witness_matches=entry_ok, matching_fresh_clear_samples=bool(ordered_fresh_clear),
                sample_count=len(clear), terminal_g=terminal_g,
                independent_occupied_at_sample_odom_g=[
                    sampled_state(series, s['odom_g'], gap) for s in clear])


def recovery_evidence(spec, attempt, linked, events, series, gap, policy):
    initial = next((b for b in linked if b['binding']['goal_id'] == spec['after_goal_id']), None)
    successor = next((b for b in linked if b['binding']['goal_id'] == spec['goal_id']), None)
    sample = attempt['sample']
    original_identity = bool(initial and initial['accepted'] and
        initial['binding']['uuid'] == attempt['original_uuid'] and
        initial['binding']['token'] == attempt['original_token'] and
        initial['native']['raw_terminal'] in ('canceled', 'aborted') and
        initial['native']['raw_terminal'] == exp02.STATUS.get(attempt['original_raw_status']) and
        initial['native']['raw_terminal_g'] <= attempt['original_terminal_g'] < event_g(attempt) and
        initial['native']['a0_terminal_ack_g'] is not None and
        initial['native']['a0_terminal_ack_g'] <= event_g(attempt) and
        attempt['original_A0_terminal_ack'] is True)
    fresh_occupied = (policy is not None and sample['occupied_by'] == [attempt['robot']]
        and sample['footprint_gap_m'] <= 0 and attempt['original_terminal_g'] < sample['odom_g']
        and 0 <= event_g(attempt) - sample['odom_g'] <= policy['max_pose_age_sim_s'] + 1e-8
        and 0 <= event_g(attempt) - sample['generated_g'] <= policy['max_pose_age_sim_s'] + 1e-8)
    continuation = next((r for r in events['continue'] if successor and
        r['goal_id'] == spec['goal_id'] and r['token'] == successor['binding']['token'] and
        attempt['journal_index'] < r['journal_index'] < successor['binding']['journal_index']), None)
    distinct = bool(successor and successor['accepted'] and continuation and
        successor['binding']['uuid'] != attempt['original_uuid'] and
        successor['binding']['token'] != attempt['original_token'] and
        event_g(continuation) <= successor['request_g'] <= spec['deadline_g'])
    physical_at_trigger = sampled_state(series, sample['odom_g'], gap)
    physical_at_terminal = initial['footprint_occupied_at_terminal'] if initial else None
    return dict(attempt=attempt, original_failure_uuid=attempt['original_uuid'],
                original_failure_status=exp02.STATUS.get(attempt['original_raw_status']),
                original_result_and_a0_ack_verified=original_identity,
                original_footprint_occupied_at_terminal=physical_at_terminal,
                runtime_fresh_owner_occupied_at_attempt=fresh_occupied,
                independent_owner_occupied_at_attempt_sample=physical_at_trigger,
                distinct_accepted_clearance_uuid=successor['binding']['uuid'] if distinct else None,
                clearance_terminal=successor['terminal'] if distinct else None,
                clearance_terminal_g=successor['terminal_g'] if distinct else None,
                recovery_trigger_verified=original_identity and fresh_occupied and physical_at_terminal is True
                and physical_at_trigger is True, same_lease_continuation=continuation,
                clearance_terminal_ack_verified=bool(distinct and
                    successor['native']['a0_terminal_ack_g'] is not None))


def fixture_cancellation(spec, request, terminals, linked, holds, series, gap, policy):
    original = next((b for b in linked if b['accepted'] and all(
        b['binding'][key] == request[key] for key in ('robot', 'goal_id', 'token', 'uuid'))), None)
    terminal = next((t for t in terminals if all(t[key] == request[key]
                    for key in ('robot', 'resource', 'goal_id', 'token', 'uuid'))), None)
    live_g, sample = event_g(request), request['sample']
    native = original['native'] if original else {}
    hold = next((h for h in holds if h['uuid'] == request['uuid'] and h['hold_end_g'] <= live_g
                and h['hold_end_kind'] == 'exp02_motion_hold_released'), None)
    independent_occupied = sampled_state(series, sample['odom_g'], gap)
    authorized = (request['intentional_fixture_perturbation'] is True
                  and request['condition'] == 'exp03_fixture_cancel_requested'
                  and (request['resource'], request['goal_id']) == (spec['resource'], spec['goal_id'])
                  and spec['trigger_g'] <= live_g <= spec['deadline_g'] and request['original_A0_admitted'] is True
                  and request['original_handle_status'] == 2 and request['original_accepted_g'] <= live_g
                  and bool(original) and original['accepted_g'] <= live_g
                  and native['a0_response_ack_g'] is not None and native['a0_response_ack_g'] <= live_g)
    scoped_result = bool(terminal and terminal['intentional_fixture_perturbation'] is True
                         and terminal['terminal'] == 'canceled' and terminal['raw_status'] == 5
                         and terminal['a0_terminal_ack'] is True and native.get('raw_status') == 5
                         and native['a0_terminal_ack_g'] is not None
                         and live_g <= native['raw_terminal_g'] <= event_g(terminal)
                         and live_g <= native['a0_terminal_ack_g'] <= event_g(terminal))
    occupied_after_hold = (bool(hold and hold['independently_verified']) and policy is not None
                           and hold['hold_end_g'] < sample['odom_g']
                           and sample['occupied_by'] == [request['robot']] and sample['footprint_gap_m'] <= 0
                           and 0 <= live_g - sample['odom_g'] <= policy['max_pose_age_sim_s'] + 1e-8
                           and 0 <= live_g - sample['generated_g'] <= policy['max_pose_age_sim_s'] + 1e-8
                           and independent_occupied is True)
    return dict(request=request, terminal=terminal, exact_admitted_original_uuid_verified=bool(authorized),
                scoped_raw_cancellation_and_a0_terminal_verified=scoped_result,
                independent_occupied_at_fixture_sample=independent_occupied,
                occupied_after_verified_hold=occupied_after_hold,
                verified=bool(authorized and scoped_result and occupied_after_hold))


def audit_leases(order, goals, journal, physical, window, model_gap, holds, session_id=None):
    profile = claimed_resources(order)
    chains = {(rid, goal_id): chain for rid, r in profile.items() for chain in r['goal_chains']
              for goal_id in chain}
    journal = list(journal)
    rows = [dict(row, journal_index=i) for i, row in enumerate(journal, 1)
            if row['kind'].startswith(PREFIX)]
    policy = next((row for row in rows if row['kind'] == PREFIX + 'profile'), None)
    close_events = [row for row in rows if row['kind'] == PREFIX + 'closed']
    recovery_policy = order.get('resource_recovery')
    fault_policy = order.get('resource_recovery_fault')
    if recovery_policy and recovery_policy.get('version') != 'exp03-resource-recovery-v1':
        raise ValueError('Unsupported resource_recovery profile version')
    if fault_policy and fault_policy.get('version') != 'exp03-recovery-cancel-v1':
        raise ValueError('Unsupported resource_recovery_fault profile version')
    recovery_rows = [dict(row, journal_index=i) for i, row in enumerate(journal, 1)
                     if row['kind'].startswith(RECOVERY_PREFIX)]
    goal_map = {(g['robot'], g['goal_id']): g for g in goals}
    action_rows = defaultdict(list)
    for row in journal:
        if row['kind'] in ('rl_actual_nav2_goal_request', 'rl_actual_nav2_goal_response',
                           'a0_safety_ack', 'rl_actual_nav2_goal_result'):
            action_rows[row.get('robot'), row.get('token'), row.get('request_uuid')].append(row)
    binds = defaultdict(list)
    leases = {}
    waits = defaultdict(list)
    errors = []
    for row in rows:
        kind, rid = row['kind'].removeprefix(PREFIX), row.get('resource')
        if kind in ('profile', 'closed'):
            continue
        if kind in ('wait', 'wait_end'):
            waits[rid, row['robot'], row['goal_id']].append(row)
            continue
        lease_id = row.get('lease_id')
        if kind == 'grant':
            if (rid, row['goal_id']) not in chains or not lease_id:
                errors.append(dict(reason='invalid_grant_identity', row=row))
            elif (rid, lease_id) in leases:
                errors.append(dict(reason='duplicate_grant', row=row))
            else:
                leases[rid, lease_id] = dict(grant=row, events=defaultdict(list))
            continue
        if kind not in ('bind', 'path', 'entry', 'clear', 'release', 'retained', 'continue'):
            continue
        if kind == 'path' and lease_id is None:
            continue
        lease = leases.get((rid, lease_id))
        if lease is None or row['robot'] != lease['grant']['robot']:
            errors.append(dict(reason='no_matching_owner_grant', row=row))
            continue
        lease['events'][kind].append(row)
        if kind == 'bind':
            binds[rid, row['robot'], row['goal_id']].append(row)

    if policy and policy.get('resources') != profile:
        errors.append(dict(reason='runtime_profile_differs_from_workorder', row=policy))
    output = []
    for (rid, lease_id), lease in leases.items():
        grant, events = lease['grant'], lease['events']
        owner = grant['robot']
        released = events['release']
        if len(released) > 1:
            errors.append(dict(reason='duplicate_release', row=released[1]))
        release = released[0] if released else None
        lo, hi = event_g(grant), event_g(release) if release else None
        series = physical.get(rid, {}).get(owner, ([], []))
        clearance = clearance_evidence(series, lo, hi, window[1], model_gap)
        runtime_samples = release_samples(release, events, policy, profile[rid]['bounds'], series, model_gap)
        initial_chain = chains[rid, grant['goal_id']]
        attempts = [r for r in recovery_rows if r['kind'] == RECOVERY_PREFIX + 'attempted'
                    and (r['resource'], r['lease_id'], r['robot']) == (rid, lease_id, owner)]
        attempt = attempts[0] if len(attempts) == 1 and recovery_policy and (
            (rid, initial_chain[-1], attempts[0]['goal_id'], attempts[0]['original_goal_id']) ==
            (recovery_policy['resource'], recovery_policy['after_goal_id'], recovery_policy['goal_id'],
             recovery_policy['after_goal_id'])) else None
        if attempts and attempt is None:
            errors.append(dict(reason='conditional_attempt_outside_sealed_recovery', row=attempts[0]))
        chain = [*initial_chain, attempt['goal_id']] if attempt else initial_chain
        def task(row):
            return goal_map.get((owner, row['goal_id']))
        linked = []
        for row in events['bind']:
            goal = task(row)
            native = native_action(row, action_rows, session_id)
            matched = same_task(row, goal) and native['request_g'] is not None
            accepted = bool(matched and native['response_g'] is not None and native['a0_request_registered']
                            and row.get('a0_registered') is True and goal['accepted_g'] is not None)
            if not matched:
                errors.append(dict(reason='bind_does_not_match_native_request', row=row))
            elif row['goal_id'] not in chain or native['request_g'] < lo:
                errors.append(dict(reason='native_request_outside_lease', row=row))
            term = goal['terminal_g'] if matched else None
            linked.append(dict(binding=row, matches_request=matched, accepted=accepted, native=native,
                               request_g=goal['request_g'] if matched else None,
                               accepted_g=goal['accepted_g'] if accepted else None,
                               terminal_g=term, terminal=goal['observed_terminal'] if matched else None,
                               footprint_occupied_at_terminal=sampled_state(series, term, model_gap),
                               lease_held_at_terminal=(lo <= term and (hi is None or term < hi))
                               if term is not None else None))
        recovery = recovery_evidence(recovery_policy, attempt, linked, events, series, model_gap, policy) if attempt else None
        needs_result_ack = bool(recovery_policy and rid == recovery_policy['resource']
                                and initial_chain[-1] == recovery_policy['after_goal_id'])
        release_binding = any(b['accepted'] and b['binding']['goal_id'] == chain[-1]
                              and same_task(release, task(b['binding']))
                              and b['native']['raw_terminal_g'] is not None
                              and b['native']['raw_terminal_g'] <= hi
                              and b['native']['raw_terminal'] == release.get('terminal')
                              and b['native']['raw_terminal_g'] <= release.get('terminal_g', -1)
                              and (not needs_result_ack or b['native']['a0_terminal_ack_g'] is not None
                                   and b['native']['a0_terminal_ack_g'] <= hi)
                              for b in linked) if release else False
        if recovery and release_binding:
            release_binding = bool(recovery['distinct_accepted_clearance_uuid'] and
                                   recovery['clearance_terminal_ack_verified'])
        retained_at_stop = (not release and any(lease_id in row['retained_leases'] for row in close_events)
                            and any(row['reason'] == 'stop_with_unreleased_lease'
                                    for row in events['retained']))
        canceled_while_occupied = any(
            b['accepted'] and b['native']['raw_terminal'] in ('aborted', 'canceled')
            and b['footprint_occupied_at_terminal'] is True for b in linked)
        if release and clearance['occupied_at_release'] is True:
            verdict = 'release_while_physically_occupied'
        elif (release and clearance.get('confirmed_clear_by_release')
              and clearance['occupied_at_release'] is False and release_binding
              and runtime_samples and runtime_samples['matching_fresh_clear_samples']):
            verdict = 'confirmed_clear_before_release'
        elif release:
            verdict = 'release_unverified'
        elif retained_at_stop and canceled_while_occupied:
            verdict = 'retained_to_stop_after_failure_while_occupied'
        elif retained_at_stop:
            verdict = 'retained_to_stop'
        else:
            verdict = 'retained_or_right_censored'
        if recovery:
            recovery['physical_release_verified'] = bool(
                recovery['recovery_trigger_verified'] and verdict == 'confirmed_clear_before_release')
        end = min(window[1], hi) if hi is not None else window[1]
        matched_holds = []
        for hold in holds:
            h = hold['end']
            if h and any(b['accepted'] and h['uuid'] == b['binding']['uuid'] for b in linked):
                g = h['sim_ns'] / exp02.NANO
                matched_holds.append(dict(hold_id=h['hold_id'], hold_end_g=g, hold_end_kind=h['kind'],
                                          uuid=h['uuid'],
                                          independently_verified=hold['verified'],
                                          footprint_occupied_at_hold_end=sampled_state(series, g, model_gap),
                                          lease_held_at_hold_end=lo <= g and (hi is None or g < hi)))
        fault_requests = [r for r in recovery_rows if r['kind'] == FAULT_PREFIX + 'cancel_requested'
                          and (r['resource'], r['lease_id'], r['robot']) == (rid, lease_id, owner)]
        fixture = fixture_cancellation(fault_policy, fault_requests[0], [
            r for r in recovery_rows if r['kind'] == FAULT_PREFIX + 'original_terminal'],
            linked, matched_holds, series, model_gap, policy) if fault_policy and len(fault_requests) == 1 else None
        if fault_requests and fixture is None:
            errors.append(dict(reason='unexpected_fixture_cancellation_count_or_profile', row=fault_requests[0]))
        output.append(dict(resource=rid, lease_id=lease_id, owner=owner, registered_goal_chain=initial_chain,
                           goal_chain=chain, recovery=recovery,
                           fixture_cancellation=fixture,
                           grant=grant, release=release, final_terminal_uuid_matched=release_binding,
                           retained_to_stop=retained_at_stop,
                           native_failure_while_occupied_observed=canceled_while_occupied,
                           footprint_occupied_at_grant=sampled_state(series, lo, model_gap),
                           runtime_release_samples=runtime_samples,
                           footprint=clearance, verdict=verdict, bound_goals=linked,
                           runtime_entry=events['entry'], runtime_clear=events['clear'],
                           runtime_retained=events['retained'], runtime_paths=events['path'],
                           runtime_continuations=events['continue'],
                           motion_holds=matched_holds, observed_lease_interval_g=[lo, end]))

    handoffs = []
    for rid in profile:
        previous = None
        for lease in sorted((r for r in output if r['resource'] == rid), key=lambda r: event_g(r['grant'])):
            if previous:
                ordered = bool(previous['release'] and
                               previous['release']['journal_index'] < lease['grant']['journal_index'])
                series = physical.get(rid, {}).get(previous['owner'], ([], []))
                at_grant = sampled_state(series, event_g(lease['grant']), model_gap)
                handoffs.append(dict(resource=rid, from_lease=previous['lease_id'],
                                     to_lease=lease['lease_id'],
                                     next_grant_g=event_g(lease['grant']),
                                     journal_release_preceded_grant=ordered,
                                     previous_owner_occupied_at_grant=at_grant,
                                     previous_release_independently_confirmed=(
                                         previous['verdict'] == 'confirmed_clear_before_release')))
                if previous['recovery']:
                    previous['recovery']['next_grant_after_independent_clear_verified'] = (
                        previous['recovery']['physical_release_verified'] and ordered and at_grant is False
                        and any(b['accepted'] for b in lease['bound_goals']))
                if not ordered:
                    errors.append(dict(reason='grant_before_previous_release', row=lease['grant']))
            previous = lease

    wait_rows = wait_evidence(waits, goal_map, binds, leases, physical, model_gap)
    return dict(profile=profile, profile_event=policy,
                close_events=close_events,
                recovery_profile=recovery_policy, recovery_events=recovery_rows,
                recovery_fault_profile=fault_policy,
                violations=[row for row in rows if row['kind'] == PREFIX + 'violation'],
                reservation_rejections=[row for row in rows if row['kind'] == PREFIX + 'reservation_rejected'],
                unleased_paths=[row for row in rows if row['kind'] == PREFIX + 'path' and not row.get('lease_id')],
                observed_event_counts=dict(Counter(row['kind'] for row in rows)),
                journal_errors=errors, leases=output, handoffs=handoffs, predispatch_waits=wait_rows,
                independent_paired_footprint_samples=paired_footprints(physical),
                active_uuid_waits=None, deadlock_count=None, livelock_count=None)


def wait_evidence(groups, goals, binds, leases, physical, gap):
    result = []
    for (rid, robot, goal_id), rows in groups.items():
        goal = goals.get((robot, goal_id))
        request = goal['request_g'] if goal else None
        future_grant = next((record['grant'] for (resource, _), record in leases.items()
                             if resource == rid and record['grant']['robot'] == robot
                             and record['grant']['goal_id'] == goal_id), None)
        for i, row in enumerate(rows):
            if row['kind'] != PREFIX + 'wait':
                continue
            start = event_g(row)
            holder = row.get('holder')
            lease = leases.get((rid, row.get('lease_id')))
            holder_releases = lease['events']['release'] if lease else []
            holder_release = event_g(holder_releases[0]) if holder_releases else None
            known_holder = bool(lease and holder == lease['grant']['robot'] and holder != robot
                                and lease['grant']['journal_index'] < row['journal_index']
                                and (not holder_releases or
                                     row['journal_index'] < holder_releases[0]['journal_index']))
            next_row = rows[i + 1] if i + 1 < len(rows) else None
            next_change = event_g(next_row) if next_row else None
            wait_end = next_row if next_row and next_row['kind'] == PREFIX + 'wait_end' else None
            grant_g = event_g(future_grant) if future_grant else None
            ends = [(g, source) for g, source in (
                (next_change, 'wait_end' if wait_end else 'wait_transition'),
                (holder_release if known_holder else None, 'holder_release'),
                (grant_g, 'waiter_grant'), (request, 'waiter_request')) if g is not None and g >= start]
            end, end_source = min(ends, key=lambda e: e[0], default=(None, None))
            matching = binds.get((rid, robot, goal_id), ())
            linked = any(same_task(bind, goal) for bind in matching)
            series = physical.get(rid, {}).get(holder, ([], []))
            result.append(dict(resource=rid, waiter=robot, waiter_goal_id=goal_id,
                               holder=holder, holder_lease_id=row.get('lease_id'),
                               holder_goal_id=row.get('holder_goal_id'), holder_uuid=row.get('holder_uuid'),
                               priority_goal_id=row.get('priority_goal_id'), reason=row['reason'],
                               start_g=start, observed_until_g=end, end_source=end_source,
                               journal_wait_end=wait_end,
                               journal_wait_end_g=event_g(wait_end) if wait_end else None,
                               duration_sim_s=end - start if end is not None else None,
                               actual_request_g=request, actual_accepted_g=goal['accepted_g'] if goal else None,
                               wait_start_to_request_sim_s=request - start
                               if request is not None and request >= start else None,
                               eventual_request_uuid=goal['uuid'] if linked else None,
                               active_waiter_uuid=None, predispatch=(request is None or start <= request),
                               known_holder=known_holder,
                               holder_occupied_at_wait_start=sampled_state(series, start, gap),
                               holder_release_g=holder_release if known_holder else None,
                               row=row))
    return result


def design_comparison(current, reference, *, descriptive=False):
    def axes(arm):
        result, order, ready = arm
        normalized_goals = [dict(g, goal_id=str(g.get('goal_id', i)))
                            for i, g in enumerate(order['goals'], 1)]
        return dict(world=ready.get('world_sha256'), starts=ready.get('common_start_xy_yaw'),
                    seeds=ready.get('fixed_seeds'), window=result['window_g'],
                    transport=ready['network'].get('ros_delay'), robot=ready.get('expected_effective_robot_sha256'),
                    navigation=ready.get('navigation_condition'), selection=ready.get('selection_condition'),
                    resources=order.get('resources'), goal_specs=[
                        {k: v for k, v in g.items() if k != 'release_g'} for g in normalized_goals],
                    goal_release_g=[g['release_g'] for g in normalized_goals],
                    motion_holds=order.get('motion_holds', {}), resource_recovery=order.get('resource_recovery', {}),
                    resource_recovery_fault=order.get('resource_recovery_fault', {}))
    left, right = axes(current), axes(reference)
    checks = {k: left[k] is not None and left[k] == right[k] for k in left}
    primary, historical = current[0], reference[0]
    variants = {primary['arm'], historical['arm']}
    planner_pair = variants == VARIANTS
    if variants <= VARIANTS:
        def runtime_sources(arm, keys):
            sources = arm['recorded_source_bindings'] or {}
            return {path: sources.get(path) for path in keys}
        a = runtime_sources(primary, COMMON_LEASE_SOURCES)
        b = runtime_sources(historical, COMMON_LEASE_SOURCES)
        checks['shared_lease_runtime_sources'] = all(a.values()) and a == b
        if planner_pair:
            def enrollment(arm):
                return {rid: sorted(tuple(chain) for chain in spec['goal_chains'])
                        for rid, spec in lease_ledger(arm)['profile'].items()}
            checks['resource_enrollment'] = enrollment(primary) == enrollment(historical)
            current_plan = current[1].get('exp03_discrete_plan')
            reference_plan = reference[1].get('exp03_discrete_plan')
            checks['discrete_graph_and_tasks'] = bool(current_plan and reference_plan and all(
                current_plan[key] == reference_plan[key] for key in ('graph', 'tasks')))
    differences = [key for key, passed in checks.items() if not passed]
    a, b = (d['motion_holds'] for d in (left, right))
    hold_contrast = (differences == ['motion_holds'] and primary['arm'] == historical['arm']
                     and all(p.get('version') == 'exp02-motion-hold-v1' for p in (a, b))
                     and a['robots'] == b['robots'] and bool(a['holds']) != bool(b['holds']))
    contrast = ('descriptive' if descriptive or differences and not hold_contrast else 'motion_hold' if hold_contrast
                else 'coordination_variant' if planner_pair else 'same_workload')
    strict = {scope: contrast != 'descriptive' and all(
        arm['original']['qualification'][f'eligible_for_{scope}_stream_comparison']
        for arm in (primary, historical)) for scope in SCOPES}
    supplemental = primary.get('auxiliary_native')
    supplemental_pair = (supplemental['eligible_for_supplemental_observation']
                         and contrast != 'descriptive'
                         and historical['original']['qualification']['eligible_for_native_stream_comparison']
                         if supplemental is not None else None)
    return dict(reference_case=historical['case_id'], design_checks=checks,
                design_matched=not differences, contrast=contrast, descriptive_by_request=descriptive,
                coordination_variants=[primary['arm'], historical['arm']], original_paired_eligibility=strict,
                supplemental_native_paired_evidence=supplemental_pair)


def assess(arm):
    ledger = lease_ledger(arm)
    owners = {(g['robot'], g['goal_id']): g for g in arm['goals']}
    leases = ledger['leases']
    recoveries = [row['recovery'] for row in leases if row['recovery'] is not None]
    fixture_audits = [row['fixture_cancellation'] for row in leases if row['fixture_cancellation'] is not None]
    fixture_verified = len(fixture_audits) == 1 and fixture_audits[0]['verified']
    release_verified = all(r.get('next_grant_after_independent_clear_verified') is True for r in recoveries)
    expected = {(rid, goal_id) for rid, r in ledger['profile'].items() for chain in r['goal_chains']
                for goal_id in chain}
    actual = {(row['resource'], b['binding']['goal_id'])
              for row in leases for b in row['bound_goals'] if b['accepted']}
    qualified = arm['original']['qualification']
    full_pose = all(qualified[k] for k in (
        'autonomy_started', 'observer_closed', 'full_window_clock', 'paired_model_coverage'))
    return dict(original_post_exit_qualified=qualified['original_post_exit_qualified'],
                observer_window_covered=full_pose,
                runtime_profile_present=ledger['profile_event'] is not None,
                runtime_close_present=bool(ledger['close_events']),
                journal_identity_consistent=not ledger['journal_errors'] if ledger['profile_event'] else None,
                runtime_violations=len(ledger['violations']) if ledger['profile_event'] else None,
                expected_and_accepted_resource_goal_count=[len(expected), len(expected & actual)],
                leases_with_sampled_entry=sum(r['footprint']['first_occupied_g'] is not None for r in leases),
                leases_with_independent_clear_before_release=sum(
                    r['verdict'] == 'confirmed_clear_before_release' for r in leases),
                releases_while_physically_occupied=sum(
                    r['verdict'] == 'release_while_physically_occupied' for r in leases),
                handoffs_while_previous_owner_physically_occupied=sum(
                    row['previous_owner_occupied_at_grant'] is True for row in ledger['handoffs']),
                failed_occupied_leases_retained_to_stop=sum(
                    row['verdict'] == 'retained_to_stop_after_failure_while_occupied'
                    for row in leases),
                recovery_attempts=len(recoveries) if ledger['recovery_profile'] else None,
                recovery_physical_release_and_next_grant_verified=release_verified if recoveries else None,
                fixture_cancellation_verified=fixture_verified if ledger['recovery_fault_profile'] else None,
                fixture_recovery_gate_verified=(fixture_verified and bool(recoveries) and release_verified)
                if ledger['recovery_fault_profile'] else None,
                all_leased_goals_succeeded=(bool(expected) and expected <= actual and all(
                    owners[(b['binding']['robot'], b['binding']['goal_id'])]['outcome'] == 'succeeded'
                    for row in leases for b in row['bound_goals'] if b['accepted'])),
                observed_all_leased_robot_footprints_in_resources=(bool(expected) and expected <= actual and all(
                    row['footprint']['first_occupied_g'] is not None for row in leases)),
                observed_full_window_zero_resource_overlap=(
                    all(overlap['duration_sim_s'] == 0 and not overlap['isolated_samples_g']
                        for rid in ledger['profile']
                        for overlap in arm['resources'][rid]['simultaneous_base_in_region'].values()) and
                    all(pair['simultaneous_occupied_samples'] == 0 for rid in ledger['profile']
                        for pair in ledger['independent_paired_footprint_samples'][rid].values())
                    if full_pose and set(ledger['profile']) <= arm['resources'].keys() else None),
                resource_overlap_sim_s={rid: {
                    pair: overlap['duration_sim_s'] for pair, overlap in row['simultaneous_base_in_region'].items()}
                    for rid, row in arm['resources'].items() if rid in ledger['profile']})


def fmt(value):
    if isinstance(value, (bool, np.bool_)):
        return 'yes' if value else 'no'
    return 'unknown' if value is None else f'{value:.3f}' if isinstance(value, float) else str(value)


def render_report(result, out_dir):
    current, *references = result['arms']
    variant = current['arm']
    ledger = lease_ledger(current)
    lines = [f"# EXP-03 {variant} {current['case_id']}", '',
             f"{current['scenario']} · G{fmt(current['window_g'][0])}–{fmt(current['window_g'][1])}",
             '', '![Lease, wait and independent footprint timeline](timeline.png)', '',
             '## Engineering and observation', '',
             '| Case | Original closure | Original post-exit pass | Auxiliary audit pass | '
             'Full paired pose coverage | ROS contact eligible | Native contact eligible | Original goals succeeded |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for arm in (current, *references):
        original = arm['original']
        q, aux = original['qualification'], arm['auxiliary']
        values = (arm['case_id'], original['closure']['state'], q['original_post_exit_qualified'],
                  aux['evidence']['pass_'] if aux else None, q['paired_model_coverage'],
                  q['eligible_for_monitored_stream_comparison'], q['eligible_for_native_stream_comparison'],
                  f"{arm['original_fixed_goal_outcome_counts'].get('succeeded', 0)}/{arm['original_fixed_goal_count']}")
        lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
    for arm in result['arms']:
        run_result = arm['run_result']
        if run_result.get('error'):
            start, elapsed = run_result['autonomy_start_sim'], run_result['sim_elapsed']
            stopped = f' at G{fmt(start + elapsed)}' if start is not None and elapsed is not None else ''
            lines.extend(['', f"- {arm['case_id']} recorded `{run_result['end_reason']}`{stopped}. "
                              f"{run_result['error']}."])
            if error := arm['recorder_error']:
                log = quote(os.path.relpath(error['path'], out_dir))
                lines.append(f"  The bag recorder logged `{error['error']}`. [bag.log, line {error['line']}]({log})")
        if error := (arm['auxiliary'] or {}).get('error'):
            lines.extend(['', f"- {arm['case_id']} auxiliary audit returned `{error}`."])
    lines.extend(['', '## Sealed profiles and source records', ''])
    for arm in result['arms']:
        def link(label, path):
            return f"[{label}]({quote(os.path.relpath(path, out_dir))})"
        paths = [('workorder', arm['workorder']), ('READY', arm['ready']), ('scene', arm['scene'])]
        if proof := arm['original']['closure'].get('proof'):
            paths.append(('original closure proof', REPO / proof))
        if arm['exp02_summary']:
            paths.append(('EXP-02 summary', arm['exp02_summary']))
        if arm_ledger := lease_ledger(arm):
            paths.append((f"{arm['arm']} allocation journal", arm_ledger['journal_path']))
            paths.append(('independent observer', arm['observer']))
        if arm['auxiliary']:
            paths.append(('auxiliary closure audit', arm['auxiliary']['source']))
        if 'auxiliary_native' in arm:
            paths.append(('supplemental native contacts', arm['auxiliary_native']['evidence']['path']))
        if relay := arm['motion_relay']:
            paths.append(('motion relay journal', relay['journal_path']))
        plan = arm['sealed_discrete_plan']
        algorithm = f" · declared planner `{plan['algorithm']}` " if plan else ' · '
        lines.append(f"- {arm['case_id']}" + algorithm + ' · '.join(link(label, path) for label, path in paths))
    discrete = [arm for arm in result['arms'] if arm['discrete_plan_audit']]
    if discrete:
        lines.extend(['', '## Discrete resource order and cost', '',
                      '| Case | Planner | Cost lower bound | Recomputed cost | Optimum verified | First visit to resource |',
                      '| --- | --- | --- | --- | --- | --- |'])
        for arm in discrete:
            proof = arm['discrete_plan_audit']
            for resource, steps in proof['discrete_resource_order'].items():
                sequence = ', '.join(f"goal {s['goal_id']} at step {s['discrete_step']}" for s in steps)
                fields = (arm['case_id'], proof['algorithm'], proof['cost_lower_bound'], proof['recomputed_cost'],
                          proof['optimum_verified'], f'{resource}, {sequence}')
                lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
        if len(discrete) > 1:
            binding = discrete[0]['map_binding']
            if all(arm['map_binding'] == binding for arm in discrete):
                lines.extend(['', f"These planner cases share world SHA-256 `{binding['world_sha256']}`, "
                              "the same start poses and the same recorded seed block."])
            first_plan = discrete[0]['sealed_discrete_plan']
            if all(p['discrete_plan_audit']['optimum_verified'] and
                   p['discrete_plan_audit']['individual_shortest_paths_conflict'] and all(
                       p['sealed_discrete_plan'][key] == first_plan[key] for key in ('graph', 'tasks'))
                   for p in discrete):
                proof = discrete[0]['discrete_plan_audit']
                costs = ' + '.join(str(v) for v in proof['individually_shortest_costs'].values())
                conflict = proof['individual_shortest_paths_conflict'][0][1]
                where = f" at vertex `{conflict[1]}` in step {conflict[0]}" if len(conflict) == 2 else ''
                lines.extend(['', f"The unique shortest paths cost {costs} steps and conflict{where}. One or more "
                              "additional steps are necessary. Both conflict-free schedules attain "
                              f"the lower bound of {proof['cost_lower_bound']}."])
    lines.extend(['', '## Physical resource order', '',
                  '| Case | Resource | Registered goal order | Actual grants | First independent footprint observations | '
                  'Independently verified releases |',
                  '| --- | --- | --- | --- | --- | --- |'])
    for arm in result['arms']:
        for resource, order in arm.get('physical_resource_order', {}).items():
            registered = ' → '.join(order['registered_goal_order'])
            granted = ' → '.join(f"{l['robot']} G{fmt(l['grant_g'])}" for l in order['observed_grants'])
            footprint = ' → '.join(f"{l['robot']} G{fmt(l['first_footprint_occupancy_g'])}"
                                   for l in order['observed_footprint_order'])
            released = ' → '.join(f"{l['robot']} G{fmt(l['release_g'])} (clear G{fmt(l['footprint_clear_confirmed_g'])})"
                                  for l in order['observed_grants'] if l['release_verified'])
            lines.append(f"| {arm['case_id']} | {resource} | {registered} | {granted or 'unknown'} | "
                         f"{footprint or 'unknown'} | {released or 'unknown'} |")
    if variant == 'C2':
        for reference in references:
            if reference['arm'] != 'C1':
                continue
            for rid, order in current['physical_resource_order'].items():
                observed = order['observed_footprint_order']
                earlier = reference['physical_resource_order'].get(rid, {}).get('observed_footprint_order', ())
                a, b = ([r['robot'] for r in rows] for rows in (observed, earlier))
                if len(a) == 2 and len(set(a)) == 2 and a == b[::-1] and all(
                        len({r['first_footprint_occupancy_g'] for r in rows}) == 2
                        for rows in (observed, earlier)):
                    lines.extend(['', f"Observed physical resource order in {rid} was "
                                  f"{' → '.join(a)} for {current['case_id']} and "
                                  f"{' → '.join(b)} for {reference['case_id']}."])
    lines.extend(['', '## Contact observations', '',
                  '| Case | ROS base stream coverage | ROS robot / obstacle episodes | '
                  'Primary native coverage | Primary native packets | Primary native non-ground episodes | '
                  'Supplemental native coverage | Supplemental native packets | Supplemental native non-ground episodes |',
                  '| --- | --- | --- | --- | --- | --- | --- | --- | --- |'])
    for arm in result['arms']:
        contact = arm['contact']
        counts = contact['ros_observed_robot_or_obstacle_episodes']
        auxiliary = arm.get('auxiliary_native', {}).get('evidence', {})
        primary_counts = arm['native_primary']['witness'] or {}
        auxiliary_counts = auxiliary.get('witness') or {}
        fields = (arm['case_id'], contact['ros_bumper_coverage'],
                  f"{counts['robot_robot']} / {counts['robot_environment']}",
                  contact['native_window_coverage'], primary_counts.get('packets'),
                  contact['native_observed_non_ground_episodes'], auxiliary.get('whole_stream_window_coverage'),
                  auxiliary_counts.get('packets'), auxiliary.get('observed_non_ground_episodes'))
        lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
    lines.extend(['', 'Contact counts describe received samples. Original eligibility also requires '
                  'engineering qualification. Supplemental stream coverage is reported separately.', '',
                  '## Leases and independent footprint', '',
                  '| Resource | Lease | Owner | Grant G | First occupied sample G | '
                  'Two clear samples confirmed G | Lease release G | Runtime clear sequence verified | Audit |',
                  '| --- | --- | --- | --- | --- | --- | --- | --- | --- |'])
    for row in ledger['leases']:
        footprint = row['footprint']
        runtime = row['runtime_release_samples']
        fields = (row['resource'], row['lease_id'], row['owner'], event_g(row['grant']),
                  footprint['first_occupied_g'], footprint['confirmed_clear_g'],
                  event_g(row['release']) if row['release'] else None,
                  runtime['matching_fresh_clear_samples'] if runtime else None, row['verdict'])
        lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
    if not ledger['leases']:
        lines.extend(['', f'No {variant} grant was recorded.'])
    if ledger['handoffs']:
        lines.extend(['', '| Resource | From → to | Next grant G | '
                      'Journal release preceded grant | Previous owner occupied at grant |',
                      '| --- | --- | --- | --- | --- |'])
        for row in ledger['handoffs']:
            fields = (row['resource'], f"{row['from_lease']} → {row['to_lease']}",
                      row['next_grant_g'], row['journal_release_preceded_grant'],
                      row['previous_owner_occupied_at_grant'])
            lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
    lines.extend(['', '## Nav2 UUID and terminal occupancy', '',
                  '| Resource | Lease | Goal | Bound UUID | Accepted G | Terminal G | Outcome | '
                  'Footprint occupied at terminal | Lease held at terminal |',
                  '| --- | --- | --- | --- | --- | --- | --- | --- | --- |'])
    for row in ledger['leases']:
        for binding in row['bound_goals']:
            b = binding['binding']
            values = (row['resource'], row['lease_id'], b['goal_id'], f"`{b['uuid']}`",
                      binding['accepted_g'], binding['terminal_g'], binding['terminal'],
                      binding['footprint_occupied_at_terminal'], binding['lease_held_at_terminal'])
            lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
    if not any(row['bound_goals'] for row in ledger['leases']):
        lines.extend(['', f'No {variant} bind was recorded. Original per-goal outcomes are in the summary.'])
    for goal in current['goals']:
        for reason in goal['reason_evidence']:
            if reason['source'] == 'stall_cancel_requested':
                detail = reason['detail']
                source = detail['source_odom_ns'] / exp02.NANO
                window = detail['window_ns'] / exp02.NANO
                lines.extend(['', f"- {goal['robot']} goal {goal['goal_id']} UUID `{goal['uuid']}` "
                                  f"had a progress-guard cancellation request at odometry G{fmt(source)}. "
                                  f"Measured displacement was {fmt(detail['displacement_m'])} m over "
                                  f"{fmt(window)} s with a required {fmt(detail['required_movement_radius_m'])} m."])
    if ledger['recovery_fault_profile']:
        lines.extend(['', '## Deliberate fixture cancellation', '',
                      '| Lease | Scoped goal UUID | Cancel request G | Raw terminal status | '
                      'Exact UUID and terminal verified | Independent footprint occupied after hold |',
                      '| --- | --- | --- | --- | --- | --- |'])
        for row in ledger['leases']:
            if fixture := row['fixture_cancellation']:
                terminal = fixture['terminal']
                values = (row['lease_id'], fixture['request']['uuid'], event_g(fixture['request']),
                          terminal['raw_status'] if terminal else None,
                          fixture['exact_admitted_original_uuid_verified']
                          and fixture['scoped_raw_cancellation_and_a0_terminal_verified'],
                          fixture['occupied_after_verified_hold'])
                lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
        for row in ledger['recovery_events']:
            if row['kind'] == FAULT_PREFIX + 'missed':
                lines.extend(['', f"Fixture cancellation missed at G{fmt(event_g(row))} (`{row['reason']}`)."])
    if ledger['recovery_profile']:
        lines.extend(['', '## Conditional clearance', ''])
        attempted = [row for row in ledger['leases'] if row['recovery']]
        if attempted:
            lines.extend(['| Lease | Failed goal UUID | Failure status | Footprint still occupied at attempt | '
                          'Clearance UUID | Clearance outcome | Physical lease release verified | Next grant verified |',
                          '| --- | --- | --- | --- | --- | --- | --- | --- |'])
            for row in attempted:
                evidence = row['recovery']
                values = (row['lease_id'], evidence['original_failure_uuid'], evidence['original_failure_status'],
                          evidence['independent_owner_occupied_at_attempt_sample'],
                          evidence['distinct_accepted_clearance_uuid'], evidence['clearance_terminal'],
                          evidence['physical_release_verified'],
                          evidence.get('next_grant_after_independent_clear_verified'))
                lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
        else:
            status = next((row for row in ledger['recovery_events']
                           if row['kind'] in (RECOVERY_PREFIX + 'skipped', RECOVERY_PREFIX + 'expired')), None)
            if status:
                label = status['kind'].removeprefix(RECOVERY_PREFIX)
                reason = f" (`{status['reason']}`)" if status.get('reason') else ''
                lines.append(f"Conditional goal {status['goal_id']} was {label} at G{fmt(event_g(status))}{reason}.")
        state = next((row['state'] for row in reversed(ledger['recovery_events'])
                      if row['kind'] == RECOVERY_PREFIX + 'closed'), None)
        lines.extend(['', f"Conditional recovery close state was `{fmt(state)}`."])
    historic = [(arm['case_id'], goal) for arm in references
                for goal in arm.get('historical_goal_occupancy', ())]
    if historic:
        lines.extend(['', '## Historical footprint and terminal timing', '',
                      '| Case | Resource | Robot / goal | Terminal G | Outcome | '
                      'Estimated occupied at terminal | Last estimated exit before observed endpoint G |',
                      '| --- | --- | --- | --- | --- | --- | --- |'])
        for case, goal in historic:
            fields = (case, goal['resource'], f"{goal['robot']}/{goal['goal_id']}", goal['terminal_g'],
                      goal['outcome'], goal['estimated_occupied_at_terminal'], goal['last_estimated_clear_g'])
            lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
    lines.extend(['', '## Predispatch dependencies', '',
                  '| Resource | Waiter goal | Reason | Observed holder | Wait start G | Dependency end G | '
                  'Dependency duration s | Journal wait end G | Waiter request G | Waiter eventual UUID |',
                  '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |'])
    for row in ledger['predispatch_waits']:
        values = (row['resource'], f"{row['waiter']}/{row['waiter_goal_id']}", row['reason'],
                  row['holder'] if row['known_holder'] else None, row['start_g'], row['observed_until_g'],
                  row['duration_sim_s'], row['journal_wait_end_g'], row['actual_request_g'],
                  row['eventual_request_uuid'])
        lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
    lines.extend(['', 'Predispatch rows describe requests held before Nav2 admission. '
                  'Active UUID waits, deadlock and livelock counts are unassessed.', ''])
    if result['motion_timeline']:
        lines.extend(['## Motion inhibition', '',
                      '| Case | Relay verified | Hold end G | Hold independently verified | First front exit G | '
                      'Last front reentry G | Sustained front clear G | '
                      'Front lease release G | Rear request G | Rear entry G | Rear entry minus front clear s |',
                      '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |'])
        for row in result['motion_timeline']:
            fields = (row['case_id'], row['relay_verified'], row['hold_end_g'], row['hold_independently_verified'],
                      row['front_first_footprint_exit_g'], row['front_last_footprint_reentry_g'],
                      row['front_footprint_clear_g'], row['front_lease_release_g'], row['rear_request_g'],
                      row['rear_footprint_entry_g'], row['rear_entry_minus_front_clear_s'])
            lines.append('| ' + ' | '.join(fmt(v) for v in fields) + ' |')
        lines.append('')
    lines.extend(['## Independent pair observations', '',
                  '| Case | Resource | Pair | Whole-window pose coverage | Shared base occupancy s | '
                  'Minimum base clearance m |',
                  '| --- | --- | --- | --- | --- | --- |'])
    for arm in result['arms']:
        for rid, resource in arm['resources'].items():
            for pair, overlap in resource['simultaneous_base_in_region'].items():
                if set(pair.split('/')) <= set(resource['nominal_participants']):
                    values = (arm['case_id'], rid, pair,
                              arm['original']['qualification']['paired_model_coverage'],
                              overlap['duration_sim_s'],
                              arm['pair_proximity'][pair]['minimum_base_clearance_m'])
                    lines.append('| ' + ' | '.join(fmt(v) for v in values) + ' |')
    lines.append('')
    for comparison in result['comparisons']:
        key = comparison['reference_case']
        differs = ', '.join(k for k, v in comparison['design_checks'].items() if not v)
        if comparison['contrast'] == 'descriptive':
            detail = f" Design fields that differ are {differs}." if differs else ' The design fields match.'
            lines.append(f"- {key} is a descriptive reference.{detail}")
        else:
            q = comparison['original_paired_eligibility']
            design = {'motion_hold': 'differs in the motion-hold schedule',
                      'coordination_variant': 'uses the paired coordination variant with a shared lease runtime',
                      'same_workload': 'matches the design fields'}[comparison['contrast']]
            lines.append(f"- {key} {design}. Original paired eligibility is "
                         f"{fmt(q['monitored'])} for ROS and {fmt(q['native'])} for native contact.")
            if comparison['supplemental_native_paired_evidence'] is not None:
                lines.append(f"  Supplemental native paired evidence is qualified "
                             f"{fmt(comparison['supplemental_native_paired_evidence'])}.")
    if ledger['violations']:
        lines.extend(['', '## Runtime violations', ''])
        for row in ledger['violations']:
            lines.append(f"- G{fmt(event_g(row))} · {row['robot']} · {row['resource']} · `{row['reason']}`")
    if ledger['journal_errors']:
        lines.extend(['', f"{len(ledger['journal_errors'])} {variant} journal inconsistencies are listed in the summary."])
    lines.extend(['', 'Times are in Gazebo seconds. The model-state timestamps use the independent '
                  'observer’s nearby clock receipts. Touching the resource boundary counts as occupied '
                  'in the discrete lease audit. Pair overlap uses the EXP-02 interpolated estimates.', ''])
    return '\n'.join(lines)


def plot_timeline(path, result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    arms = result['arms']
    names = sorted({*lease_ledger(arms[0])['profile'], *(r for arm in arms for r in arm['resources'])})
    panels = [(arm, resource) for arm in arms for resource in names
              if resource in arm['resources'] or resource in lease_ledger(arm).get('profile', {})]
    fig, axes = plt.subplots(len(panels), 1, squeeze=False, figsize=(11, 2.25 * len(panels) + .7),
                             layout='constrained')
    for ax, (arm, rid) in zip(axes[:, 0], panels):
        data = arm['resources'].get(rid, {})
        ledger = lease_ledger(arm)
        gaps = {tuple(gap) for p in arm['pair_proximity'].values()
                for gap in p['model_coverage']['missing_intervals_g']}
        for lo, hi in sorted(gaps):
            ax.axvspan(lo, hi, alpha=.14, color='#65727A')
        for y, robot in enumerate(ROBOTS):
            occupancy = data.get('base_in_region', {}).get(robot, {})
            for lo, hi in occupancy.get('intervals_g', ()):
                ax.hlines(y, lo, hi, color='#124A67', linewidth=5)
            ax.scatter(occupancy.get('isolated_samples_g', ()),
                       [y] * len(occupancy.get('isolated_samples_g', ())), marker='s', color='#124A67', s=8)
            for lease in (r for r in ledger.get('leases', ()) if r['resource'] == rid and r['owner'] == robot):
                lo, hi = lease['observed_lease_interval_g']
                ax.hlines(y+.21, lo, hi, color='#32906C', linewidth=3,
                          linestyle='-' if lease['release'] else '--')
                for b in lease['bound_goals']:
                    for field, marker in (('accepted_g', 'o'), ('terminal_g', 'x')):
                        if b[field] is not None:
                            ax.scatter(b[field], y+.21, marker=marker, s=25, color='#1E5C45', zorder=4)
            for wait in (r for r in ledger.get('predispatch_waits', ())
                         if r['resource'] == rid and r['waiter'] == robot):
                start, end = wait['start_g'], wait['observed_until_g']
                if end is not None:
                    ax.hlines(y-.2, start, end, color='#C46C25', linewidth=3)
                ax.scatter(start, y-.2, marker='>', s=19, color='#C46C25')
            for hold in (h for h in arm['motion_holds'] if h['profile']['resource'] == rid
                         and h['profile']['robot'] == robot and h['start'] and h['end']):
                a, b = (hold[k]['sim_ns'] / exp02.NANO for k in ('start', 'end'))
                ax.hlines(y-.34, a, b, color='#8C4A8C', linewidth=3)
        for pair in data.get('simultaneous_base_in_region', {}).values():
            for lo, hi in pair['intervals_g']:
                ax.axvspan(lo, hi, alpha=.13, color='#CA3B43')
        ax.set(xlim=arm['window_g'], ylim=(-.48, 2.5), yticks=range(len(ROBOTS)), yticklabels=ROBOTS,
               title=f"{arm['case_id']} · {arm['arm']} · {rid} · {arm['original']['closure']['state']}")
        ax.grid(axis='x', alpha=.22)
    axes[-1, 0].set_xlabel('Gazebo simulation time (s)')
    legend = [('Base footprint', '#124A67', None), ('Lease', '#32906C', None),
              ('Predispatch wait', '#C46C25', '>'), ('Motion hold', '#8C4A8C', None),
              ('Accepted', '#1E5C45', 'o'), ('Terminal', '#1E5C45', 'x'),
              ('Overlap', '#CA3B43', None), ('Pose gap', '#65727A', None)]
    axes[0, 0].legend(handles=[Line2D([], [], color=color, marker=marker, label=label)
                              for label, color, marker in legend],
                      loc='lower left', bbox_to_anchor=(0, 1.21), ncol=8, frameon=False, fontsize=8)
    fig.savefig(path, dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True, help='closed C1 or C2 run directory')
    parser.add_argument('--reference', type=Path, action='append', default=[],
                        help='closed reference run directory, repeatable')
    parser.add_argument('--descriptive-reference', type=Path, action='append', default=[],
                        help='closed reference run directory for descriptive comparison, repeatable')
    parser.add_argument('--calibration', type=Path, help='actual EXP-02 contact calibration summary')
    parser.add_argument('--auxiliary-audit', type=Path, action='append', default=[],
                        help='optional exp02-optional-cli-audit-v1 JSON, repeatable')
    parser.add_argument('--auxiliary-native', type=Path, help='optional supplemental native stream for --run')
    parser.add_argument('--output', type=Path, required=True, help='new directory for report, JSON and plot')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('--output must be a new directory')
    try:
        primary = load_arm(args.run, args, primary=True)
        references = [(load_arm(run, args), descriptive)
                      for paths, descriptive in ((args.reference, False), (args.descriptive_reference, True))
                      for run in paths]
    except ValueError as exc:
        parser.error(str(exc))
    arms = [primary[0], *(arm[0] for arm, _ in references)]
    result = dict(schema=f"exp03-{arms[0]['arm'].lower()}-analysis-v1",
                  arms=arms, motion_timeline=motion_timeline(arms),
                  comparisons=[design_comparison(primary, ref, descriptive=descriptive)
                               for ref, descriptive in references],
                  observations=assess(primary[0]))
    args.output.mkdir(parents=True)
    write_json(args.output / 'summary.json', result)
    (args.output / 'report.md').write_text(render_report(result, args.output))
    plot_timeline(args.output / 'timeline.png', result)
    print(json.dumps(dict(case_id=primary[0]['case_id'], output=str(args.output),
                          observations=result['observations']), allow_nan=False))


if __name__ == '__main__':
    main()
