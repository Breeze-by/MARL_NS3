#!/usr/bin/env python3
"""EXP-02 S07 paired extraction, from sealed READY and independent EXP-02 summaries.

Register both arms before launch with identical world, spawn, seeds, Nav2 and
workload. Use one nominated delay hold and the same relay with no holds for
control. Driver polling gap and independent pose gap are fixed below. A null
in the output means unavailable or censored. Resource timestamps are the
analyzer's sampled-footprint crossing estimates in Gazebo seconds.
"""

import argparse
import csv
import json
import math
from pathlib import Path


NS = 1_000_000_000
DRIVER_GAP_S = 0.20
POSE_GAP_S = 0.25
VER = 'exp02-motion-hold-v1'
SOURCES = ('tools/exp02/motion_hold.py', 'tools/exp02/motion_hold_launch.py')


def read(path):
    return json.loads(path.read_text())


def jsonl(path):
    if not path.is_file():
        return []
    with path.open() as stream:
        return [json.loads(line) for line in stream if line.endswith('\n')]


def load_arm(repo, ready_path, summary_path):
    ready, summary = read(ready_path), read(summary_path)
    run = repo / ready['case_relative_phase']
    order_path = repo / ready['exp02']['workorder']
    scene_path = repo / ready['scene_relative_phase']
    order, scene = read(order_path), read(scene_path)
    if (summary['schema'] != 'exp02-analysis-v1' or summary['case_id'] != run.name
            or not any(available and (repo / name).resolve() == order_path.resolve()
                       for name, available in summary['files'].items())
            or summary['window_g'] != order.get('window_g', [order['start_g'], order['end_g']])
            or order['motion_holds'] != ready['exp02']['motion_hold_profile']):
        raise ValueError(f'Evidence does not match the sealed case {run}')
    paths = {'ready': ready_path, 'summary': summary_path, 'scene': scene_path, 'workorder': order_path,
             'relay_launch': run / 'motion-hold-launch.json', 'relay': run / 'motion-hold.jsonl',
             'driver': run / 'drive_diagnostics.csv', 'trajectory': run / 'trajectories.csv'}
    launch = read(paths['relay_launch']) if paths['relay_launch'].is_file() else None
    session = ready['network']['session_id']
    rows = jsonl(paths['relay'])
    if any(row.get('session_id') != session for row in rows) or (launch and launch['session_id'] != session):
        raise ValueError(f'Relay evidence session differs for {run}')
    return ready, summary, order, scene, launch, rows, paths


def graph_evidence(rows, robots, lo, hi):
    snapshots = [r for r in rows if r['kind'] == 'exp02_motion_graph' and r['sim_ns'] is not None]
    by_robot = {}
    for robot in robots:
        prior = [r for r in snapshots if r['robot'] == robot and r['sim_ns'] <= lo * NS]
        changes = [r for r in snapshots if r['robot'] == robot and lo * NS < r['sim_ns'] < hi * NS]
        by_robot[robot] = bool(prior[-1]['ready'] and all(r['ready'] for r in changes)) if prior else None
    return dict(ready_through_window=by_robot,
                fault_events=[r for r in rows if r['kind'] == 'exp02_motion_relay_fault'],
                relay_closed=bool(rows and rows[-1]['kind'] == 'exp02_motion_relay_end'))


def goal(summary, robot, goal_id):
    row = next((g for g in summary['task_goals'] if g['robot'] == robot and g['goal_id'] == goal_id), {})
    keys = ('robot', 'goal_id', 'uuid', 'token', 'release_g', 'accepted_g', 'terminal_g',
            'outcome', 'observed_terminal', 'terminal_source', 'reason_evidence')
    return {key: row.get(key) for key in keys} | dict(robot=robot, goal_id=goal_id)


def crossing(summary, hold, front, rear):
    pair = '/'.join(sorted((front['robot'], rear['robot'])))
    coverage = summary['pair_proximity'].get(pair, {}).get('model_coverage', {})
    gap = coverage.get('max_gap_sim_s')
    resource = summary['resource_evidence'].get(hold['resource'])
    complete = bool(resource and gap is not None and gap <= POSE_GAP_S
                    and coverage.get('missing_intervals_g') == []
                    and summary['qualification']['paired_model_coverage'])
    out = dict(paired_pose_coverage=complete, max_pose_gap_s=gap, front_entry_g=None, front_clear_g=None,
               rear_entry_g=None, overlap_s=None, overlap_intervals_g=None)
    if not complete:
        return out
    stop = summary['window_g'][1]
    occupants = resource['base_in_region']
    for label, task in (('front', front), ('rear', rear)):
        if task['accepted_g'] is None:
            continue
        interval = next((interval for interval in occupants[task['robot']]['intervals_g']
                         if interval[0] >= task['accepted_g']), None)
        if interval:
            out[label + '_entry_g'] = interval[0]
            if label == 'front' and interval[1] < stop:
                out['front_clear_g'] = interval[1]
    if front['accepted_g'] is None or rear['accepted_g'] is None:
        return out
    shared = resource['simultaneous_base_in_region'][pair]
    lo = min(front['accepted_g'], rear['accepted_g'])
    overlaps = [[max(lo, a), b] for a, b in shared['intervals_g'] if b > lo]
    out.update(overlap_s=sum(b-a for a, b in overlaps), overlap_intervals_g=overlaps,
               isolated_overlap_samples_g=[g for g in shared['isolated_samples_g'] if g >= lo])
    return out


def drive_zero(path, robot, lo, hi):
    if not path.is_file() or hi <= lo:
        return None
    with path.open(newline='') as stream:
        samples = [(float(r['driver_sim']), r) for r in csv.DictReader(stream) if r['robot'] == robot
                   and lo <= float(r['driver_sim']) < hi]
    if not samples:
        return None
    samples.sort(key=lambda row: row[0])

    def zero(g, r):
        return (float(r['state_sync']) == 1 and float(r['target_x']) == float(r['target_rot']) == 0
                and 0 <= g - float(r['rx_sim']) <= DRIVER_GAP_S)

    first = next((g for g, row in samples if zero(g, row)), None)
    retained = [(g, row) for g, row in samples if first is not None and g >= first]
    times = sorted({lo, hi, *(g for g, _ in retained)})
    gap = max(b - a for a, b in zip(times, times[1:]))
    sequences = len({row['consumed_seq'] for _, row in retained})
    verified = sequences >= 2 and gap <= DRIVER_GAP_S and all(zero(g, row) for g, row in retained)
    return dict(verified=verified, first_driver_zero_g=first, max_gap_s=gap, distinct_consumed_commands=sequences,
                samples=len(retained))


def truth_displacement(path, robot, lo, hi):
    samples = []
    if path.is_file():
        with path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                if row['robot'] == robot:
                    sample = tuple(float(row[k]) for k in ('sim_s', 'x', 'y'))
                    if lo <= sample[0] < hi and all(map(math.isfinite, sample)):
                        samples.append(sample)
    samples.sort(key=lambda sample: sample[0])
    stamps = {g for g, _, _ in samples}
    edges = sorted({lo, hi} | stamps)
    gaps = [(a, b) for a, b in zip(edges, edges[1:])]
    missing = [[a, b] for a, b in gaps if b - a > POSE_GAP_S]
    measured = len(stamps) >= 2 and not missing
    return dict(max_xy_displacement_m=max(math.dist(sample[1:], samples[0][1:]) for sample in samples)
                if measured else None, coverage_complete=measured, unique_sim_samples=len(stamps),
                first_sample_g=samples[0][0] if samples else None, last_sample_g=samples[-1][0] if samples else None,
                max_gap_s=max((b-a for a, b in gaps), default=None), missing_intervals_g=missing,
                reference='First independent Gazebo model position received inside [hold start, hold end). '
                          'Observer sim_s uses its most recent /clock; displacement is a sampled XY maximum.')


def contact_scope(summary):
    ros, native = summary['contact'], summary['native_contact']
    return dict(ros_bumper_coverage=ros['qualified_negative_for_monitored_stream'],
                ros_observed_robot_or_obstacle_episodes={k: ros['model_event_counts'].get(k, 0)
                                                        for k in ('robot_robot', 'robot_environment')},
                native_window_coverage=native['whole_stream_window_coverage'],
                native_qualified=native['eligible_for_native_stream_comparison'],
                native_observed_non_ground_episodes=native['observed_non_ground_episodes'])


def hold_evidence(rows, hold, drive_path, front, crossing_arm):
    matched = [r for r in rows if r.get('hold_id') == hold['id'] and r.get('robot') == hold['robot']
               and r.get('goal_id') == hold['goal_id'] and r.get('resource') == hold['resource']
               and front['uuid'] and r.get('uuid') == front['uuid'] and r.get('token') == front['token']]
    opened = next((r for r in matched if r['kind'] == 'exp02_motion_hold_started'), None)
    end = next((r for r in matched if r['kind'] in ('exp02_motion_hold_released', 'exp02_motion_hold_aborted')), None)
    result = dict(accepted_uuid=front['uuid'] if front['accepted_g'] is not None else None,
                  start=opened, end=end, nonzero_requests_zeroed=None, driver_zero=None,
                  same_uuid_succeeded_after_release=None,
                  entered_before_hold=None, release_after_actual_rear_entry=None, verified=False)
    if not opened or not end or front['accepted_g'] is None:
        return result
    lo, hi = opened['sim_ns']/NS, end['sim_ns']/NS
    commands = [r for r in matched if r['kind'] == 'exp02_motion_command' and r['state'] == 'holding'
                and opened['sim_ns'] <= r['sim_ns'] < end['sim_ns']]
    positive = [r for r in commands if r['safety_permitted'] and any(r['requested']) and not any(r['applied'])]
    driver = drive_zero(drive_path, hold['robot'], positive[0]['sim_ns']/NS, hi) if positive else None
    entered, clear, rear_entry = (crossing_arm[k] for k in ('front_entry_g', 'front_clear_g', 'rear_entry_g'))
    entered_before = entered <= lo and (clear is None or clear >= lo) if entered is not None else None
    retained_through = (clear is None or clear >= hi) if entered_before else None
    fixed = (hold['start_g'] <= lo <= hold['start_g'] + 0.10
             and hold['release_g'] <= hi <= hold['release_g'] + 0.10)
    verified = (end['kind'] == 'exp02_motion_hold_released' and fixed and front['accepted_g'] <= lo < hi
                and (front['terminal_g'] is None or front['terminal_g'] >= hi)
                and bool(positive) and not any(any(r['applied']) for r in commands)
                and driver is not None and driver['verified'] and retained_through is True)
    return dict(result, nonzero_requests_zeroed=len(positive), driver_zero=driver, entered_before_hold=entered_before,
                front_occupied_through_release=retained_through,
                same_uuid_succeeded_after_release=(end['kind'] == 'exp02_motion_hold_released'
                    and front['observed_terminal'] == 'succeeded' and front['terminal_g'] >= hi
                    if front['terminal_g'] is not None else None),
                release_after_actual_rear_entry=hi >= rear_entry if rear_entry is not None else None,
                verified=verified)


def analyze(control, delay, follower_goal):
    left, right = control[0], delay[0]
    control_profile, delay_profile = (arm[2]['motion_holds'] for arm in (control, delay))
    hold, = delay_profile['holds']
    robots = control_profile['robots']
    order_a, order_b = control[2], delay[2]
    graph_proof_a, graph_proof_b = control[4], delay[4]
    checks = dict(
        world=left['world_sha256'] == right['world_sha256'] == control[3]['world_sha256'] == delay[3]['world_sha256'],
        initial_poses=control[3]['robots'] == delay[3]['robots'] and left['common_start_xy_yaw'] == right['common_start_xy_yaw'],
        seeds=left['fixed_seeds'] == right['fixed_seeds'] and control[3]['physics_seed'] == delay[3]['physics_seed'],
        workload=all(order_a.get(k) == order_b.get(k) for k in ('goals', 'resources', 'injections', 'endpoint_contract')),
        evaluation_window=control[1]['window_g'] == delay[1]['window_g'],
        baseline=all(left[k] == right[k] for k in ('actual_parameters', 'expected_effective_robot_sha256'))
                 and all(left['network'][k] == right['network'][k] for k in ('mode', 'direct_reference', 'ros_delay', 'execution_profile'))
                 and left['network']['direct_reference'] is True and left['network']['mode'] == 'A',
        intervention_only=(control_profile['version'] == delay_profile['version'] == VER
                           and not control_profile['holds'] and robots == delay_profile['robots']),
        exact_relay_code=all(left['exp02']['source_bindings'][p] == right['exp02']['source_bindings'][p] for p in SOURCES),
        same_relay_remaps=(all(graph_proof_a[k] == graph_proof_b[k] for k in ('version', 'robots', 'remaps'))
                           if graph_proof_a and graph_proof_b else None))
    runs = {}
    for label, arm in (('control', control), ('delay', delay)):
        summary, order, rows, paths = arm[1], arm[2], arm[5], arm[6]
        lo, hi = summary['window_g']
        graph_start = max(lo, min(g['release_g'] for g in order['goals']))
        front, rear = goal(summary, hold['robot'], hold['goal_id']), goal(summary, 'tb2', follower_goal)
        runs[label] = dict(case=summary['case_id'], qualified=summary['qualification']['eligible_for_monitored_stream_comparison'],
                           graph=graph_evidence(rows, robots, graph_start, hi), front=front, rear=rear,
                           crossing=crossing(summary, hold, front, rear),
                           contacts=contact_scope(summary),
                           provenance={key: str(path) for key, path in paths.items()})
    control_cross, delay_cross = (runs[label]['crossing'] for label in ('control', 'delay'))
    clear, rear = control_cross['front_clear_g'], control_cross['rear_entry_g']
    delayed_clear = delay_cross['front_clear_g']
    hold_check = hold_evidence(delay[5], hold, delay[6]['driver'], runs['delay']['front'], delay_cross)
    if hold_check['start'] and hold_check['end']:
        lo, hi = (hold_check[key]['sim_ns']/NS for key in ('start', 'end'))
        hold_check['truth_displacement'] = truth_displacement(delay[6]['trajectory'], hold['robot'], lo, hi)
    else:
        hold_check['truth_displacement'] = None
    base_witness = clear < rear if clear is not None and rear is not None else None
    clean = all(arm['qualified'] and arm['graph']['relay_closed'] and not arm['graph']['fault_events']
                and all(v is True for v in arm['graph']['ready_through_window'].values()) for arm in runs.values())
    usable = all(v is True for v in checks.values()) and clean and base_witness is True and hold_check['verified']
    return dict(schema='exp02-s07-paired-v1', match=checks, limits=dict(driver_gap_s=DRIVER_GAP_S, pose_gap_s=POSE_GAP_S),
                arms=runs, scheduled_hold=hold, hold_evidence=hold_check, baseline_cleared_before_rear_entry=base_witness,
                measured_front_clear_shift_s=delayed_clear-clear if clear is not None and delayed_clear is not None else None,
                paired_delay_witness=usable, provenance_basis='Sealed READY, scene/workorder and causal relay witness; '
                'independent analyzer footprint estimates and local drive-consumption observations.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arm in ('control', 'delay'):
        parser.add_argument(f'--{arm}-ready', type=Path, required=True)
        parser.add_argument(f'--{arm}-summary', type=Path, required=True)
    parser.add_argument('--follower-goal', default='5', help='tb2 crossing goal ID in each sealed workorder')
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    control = load_arm(repo, args.control_ready, args.control_summary)
    delay = load_arm(repo, args.delay_ready, args.delay_summary)
    print(json.dumps(analyze(control, delay, args.follower_goal), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
