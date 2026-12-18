"""Summarize one s04r07-matched Rooms pilot from independently analyzed runs."""

import argparse
from collections import Counter, defaultdict
import csv
from itertools import pairwise
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'workspace/src/multi_robot_exploration')]
from tools.exp02 import analyze as exp02
from tools.exp03.analyze import native_action
from tools.exp03.exploration_fence import PROTECTED
from tools.exp03.resource_leasing import CLEAR_SAMPLES, MAX_CLEAR_GAP_S, RADIUS_M, ROBOTS, footprint_gap


HORIZON = 120.
MAX_HOLD = 2.  # Simulation seconds, including the interval to the 120 s endpoint.


def read(path):
    return json.loads(path.read_text())


def coverage_metrics(path, full):
    with path.open() as stream:
        samples = [(float(row['elapsed_sim_s']), float(row['coverage']))
                   for row in csv.DictReader(stream) if row['map_quality_valid'] == 'True'
                   and 0 <= float(row['elapsed_sim_s']) <= HORIZON]
    thresholds = [next((t for t, coverage in samples if coverage >= limit), None)
                  for limit in (.90, .95)]
    # A missing or invalid baseline does not license interpolation from t=0.
    auc = None
    if full and samples and samples[0][0] == 0:
        extended = samples + [(HORIZON, 0.)]
        gaps = [((b-a), cov) for (a, cov), (b, _) in zip(extended, extended[1:])]
        if all(0 <= gap <= MAX_HOLD for gap, _ in gaps):
            auc = sum(gap * cov for gap, cov in gaps) / HORIZON
    return dict(T90_s=thresholds[0], T95_s=thresholds[1], AUC=auc,
                coverage_last=samples[-1][1] if samples else None,
                coverage_last_s=samples[-1][0] if samples else None,
                quality_valid_samples=len(samples)), samples


def observer_tracks(case, report):
    path = case.parent / 'observe' / f'{case.name}.jsonl'
    age = report['analysis_parameters']['clock_max_age']
    rows = (dict(row, g=g) for row in exp02.jsonl(path)
            if row['kind'] == 'model_states' and (g := exp02.time_tag(row, age)) is not None)
    return exp02.model_samples(rows, *report['window_g'], ROBOTS)[0]


def outside_protection(xy, radius):
    return all(footprint_gap(box, xy) > radius - RADIUS_M for box in PROTECTED)


def crossing_evidence(row, door, tracks, start, end, radius, gap):
    """Require one continuous observed transit through the opening and a clear exit."""
    robot, direction, release = row['robot'], row['direction'], row['sim']
    x0, y0, x1, y1 = door['bounds']
    middle = (y0 + y1) / 2
    poses = tracks[robot]
    times = sorted(t for t in poses if start <= t <= release)
    intervals = door['base_in_region'][robot]['intervals_g']
    visits = [(a, b) for a, b in intervals if start <= a < b <= end]
    if not times or any(b - a > gap for a, b in pairwise([start, *times, release])):
        return False, False
    terminal_samples = [t for t in times if t > end]
    clear = bool(terminal_samples) and all(outside_protection(poses[t][:2], radius)
                                           for t in terminal_samples[-CLEAR_SAMPLES:])
    if direction not in (-1, 1) or len(visits) != 1:
        return False, clear
    first, last = visits[0]
    through = (direction * (poses[times[0]][1] - middle) < 0
               and any(first <= t <= last and x0 < poses[t][0] < x1 and y0 <= poses[t][1] <= y1
                       for t in times)
               and any(last < t <= end for t in times)
               and all(direction * (poses[t][1] - middle) > 0 for t in times if t > last))
    return through, clear


def nav_history(events, actions, registry, drives, cutoff):
    """Audit each original action, including leases continued or still held at cutoff."""
    session = registry['session_id']
    grants = [e for e in events if e['kind'] == 'exp03_h11_lease_acquired']
    history = {}
    for grant in grants:
        robot, token, lease = (grant[k] for k in ('robot', 'token', 'lease_id'))
        bound = {e['kind'].removeprefix('exp03_h11_'): e for e in events
                 if (e.get('robot'), e.get('token'), e.get('lease_id'), e.get('session_id'))
                 == (robot, token, lease, session) and e['sim'] <= cutoff}
        accepted = bound.get('nav_accepted', {})
        terminal = bound.get('nav_terminal', {})
        continued = bound.get('lease_continued')
        release = bound.get('lease_released')
        until = (continued or release or {}).get('sim', cutoff)
        uuid = accepted.get('uuid') or bound.get('nav_rejected', {}).get('uuid')
        native = native_action(dict(grant, uuid=uuid), actions, session)
        status = native['raw_status']
        acks = set()
        for event in registry['events']:
            request, reply = event.get('request', {}), event.get('reply', {})
            if not reply.get('ok') or not all(
                    (r.get('session_id'), r.get('robot'), r.get('token'), r.get('uuid'))
                    == (session, int(robot[2:]), token, uuid) for r in (request, reply)):
                continue
            kind = request['kind']
            if reply['kind'] != kind:
                continue
            if (kind == 'request' and reply.get('registered')
                    or kind == 'response' and request.get('accepted') and request.get('accepted_uuid') == uuid
                    or kind == 'result' and request.get('raw_status') == status):
                acks.add(kind)
        start, end = accepted.get('sim'), terminal.get('sim')
        timeline = [grant['sim'], native['request_g'], native['response_g'], native['a0_response_ack_g'],
                    start, native['raw_terminal_g'], native['a0_terminal_ack_g'], end, until]
        ordered = None not in timeline and timeline == sorted(timeline)
        matched = (ordered and grant['session_id'] == session and terminal['uuid'] == uuid
                   and terminal['raw_status'] == status and native['a0_request_registered']
                   and acks == {'request', 'response', 'result'})
        forwards = [g for g in drives[robot, uuid, lease, session]
                    if start is not None and start <= g <= min(native['raw_terminal_g'] or until, until)]
        predecessor = grant.get('predecessor_lease_id')
        linked = None
        if predecessor is not None:
            prev = history.get(predecessor, {})
            linked = bool(prev.get('verified_terminal') and prev['robot'] == robot and prev['token'] + 1 == token
                          and prev['uuid'] == grant['predecessor_uuid'] != uuid and uuid
                          and prev['successor_lease_id'] == lease and prev['successor_token'] == token
                          and prev['until_g'] == grant['sim'] and prev['verified_handoff_out'])
        history[lease] = dict(
            session_id=session, robot=robot, token=token, uuid=uuid, lease=lease, acquired_g=grant['sim'],
            accepted_g=start, terminal_g=end, native=native, ordered=ordered, a0_ack=sorted(acks),
            verified_terminal=matched, forwarded_same_uuid=bool(forwards), forward_events=len(forwards),
            predecessor_lease_id=predecessor, verified_predecessor=linked,
            successor_lease_id=(continued or {}).get('successor_lease_id'),
            successor_token=(continued or {}).get('successor_token'),
            verified_handoff_out=bool(continued and not release and matched and status in (5, 6)
                                      and continued['released_to_idle'] is False and continued['uuid'] == uuid
                                      and continued['raw_status'] == status),
            disposition='continued' if continued else 'released' if release else 'held_at_cutoff',
            until_g=until, observed_hold_s=until-grant['sim'],
            observed_post_terminal_hold_s=until-end if end is not None else None)
    return history


def nav_release(row, history, door, tracks, radius, gap):
    robot, token, uuid, lease = (row[k] for k in ('robot', 'token', 'uuid', 'lease_id'))
    released = row['sim']
    info = history[lease]
    grant, accepted, end = info['acquired_g'], info['accepted_g'], info['native']['raw_terminal_g']
    matched = (info['verified_terminal'] and info['verified_predecessor'] is not False
               and info['disposition'] == 'released' and released == info['until_g']
               and (row['session_id'], robot, token, uuid)
               == (info['session_id'], info['robot'], info['token'], info['uuid']))
    through = clear = samples_ok = peers_clear = False
    if matched:
        through, clear = crossing_evidence(row, door, tracks, accepted, end, radius, gap)
        peers_clear = True
        for peer in ROBOTS:
            if peer == robot:
                continue
            times = sorted(t for t in tracks[peer] if grant <= t <= released)
            if (not times or any(b - a > gap for a, b in pairwise([grant, *times, released]))
                    or any(not outside_protection(tracks[peer][t][:2], radius) for t in times)):
                peers_clear = False
        stamps = [s['stamps'] for s in row['clear_samples']]
        samples_ok = (len(stamps) >= CLEAR_SAMPLES and all(len(stamp) == 2 for stamp in stamps)
                      and min(stamps[0]) > info['terminal_g']
                      and max(stamps[-1]) <= released and all(
                          0 < b - a <= MAX_CLEAR_GAP_S for series in zip(*stamps) for a, b in pairwise(series)))
    verified = (matched and row['crossed'] and row.get('entry_g') is not None and accepted <= row['entry_g'] <= end
                and info['native']['raw_status'] == row['raw_status'] == 4
                and info['forwarded_same_uuid'] and through and clear and samples_ok and peers_clear)
    return dict(info, execution='nav_lease', released_g=released, runtime_crossed=row['crossed'],
                direction=row['direction'], entry_g=row.get('entry_g'),
                independent_body_entered_and_exited=through, independently_clear=clear,
                peers_outside_protected_envelope=peers_clear,
                clear_samples=row['clear_samples'], fresh_clear_samples=samples_ok, verified_crossing=verified)


def drive_metrics(journal, samples, window):
    """Integrate driver targets only during HQ-confirmed NavigateToPose execution."""
    start, cutoff = window
    def key(e):
        return e['robot'], e['token'], e['request_uuid']

    results = {key(e): e for e in journal if e['kind'] == 'rl_actual_nav2_goal_result'
               and e['sim'] <= cutoff}
    intervals, first = defaultdict(list), {}
    for e in journal:
        if e['kind'] != 'rl_actual_nav2_goal_response' or not e['accepted']:
            continue
        robot, token, uuid = key(e)
        if e['accepted_uuid'] != uuid:
            raise ValueError('Accepted NavigateToPose UUID differs from the submitted UUID')
        terminal = results.get(key(e), {})
        left, right = max(start, e['sim']), terminal.get('sim', cutoff)
        if left >= right:
            continue
        intervals[robot].append((left, right))
        first.setdefault(robot, dict(token=token, uuid=uuid, accepted_g=e['sim'],
                                     terminal_g=terminal.get('sim'), raw_status=terminal.get('raw_status'),
                                     outcome=exp02.STATUS.get(terminal.get('raw_status'), 'open_at_cutoff')))
    targets = defaultdict(list)
    for r in samples:
        zero_target = float(r['target_x']) == 0 and float(r['target_rot']) == 0
        targets[r['robot']].append((float(r['driver_sim']), zero_target))

    def summary(active, observed, zero, stops):
        return dict(active_s=round(active, 6), observed_s=round(observed, 6), zero_s=round(zero, 6),
                    zero_fraction=zero / observed if observed else None, nonzero_to_zero=stops)

    robots = {}
    for robot in ROBOTS:
        active = observed = zero = 0.
        stops = 0
        for left, right in intervals[robot]:
            active += right - left
            moving = False
            for (t, is_zero), (next_t, _) in pairwise(targets[robot]):
                if t >= right:
                    break
                dt = min(next_t, right) - max(t, left)
                if dt <= 0:
                    continue
                observed += dt
                if is_zero:
                    zero += dt
                    stops += moving
                moving = not is_zero
        robots[robot] = dict(summary(active, observed, zero, stops), first_accepted=first.get(robot))
    total = summary(*(sum(r[k] for r in robots.values())
                      for k in ('active_s', 'observed_s', 'zero_s', 'nonzero_to_zero')))
    return dict(scope='HQ NavigateToPose accepted UUID to matched result or window cutoff, summed robot-seconds',
                sampling='Hold driver target_x and target_rot on [driver_sim,next_driver_sim), clipped per UUID. '
                         'Both zero counts as zero. Fraction uses observed time. Transitions reset per UUID.',
                robots=robots, total=total)


def coordination(case, door, report, config, journal):
    nav = config.get('execution') == 'nav_lease'
    events = [row for row in journal if row['kind'].startswith('exp03_h11_')]
    counts = Counter(row['kind'].removeprefix('exp03_h11_') for row in events)
    child_events, actions = {}, defaultdict(list)
    for row in journal:
        if row['kind'].startswith('exp03_exploration_child_'):
            child_events.setdefault(row['request_uuid'], []).append(row)
        elif row['kind'].startswith('rl_actual_nav2_goal_') or row['kind'] == 'a0_safety_ack':
            actions[row['robot'], row['token'], row['request_uuid']].append(row)
    relay = case / 'exploration-relay.jsonl'
    forwarded, drives = {}, defaultdict(list)
    if relay.is_file():
        with relay.open() as stream:
            for line in stream:
                if '"forward_smoother"' in line:
                    row = json.loads(line)
                    if nav:
                        drives[row['robot'], row.get('nav_uuid'), row.get('lease_id'), row['session_id']].append(row['g'])
                    else:
                        forwarded.setdefault((row['robot'], row['uuid']), []).append(row['g'])
    admitted, parked, parked_wait = {}, {}, {}
    for row in events:
        kind = row['kind']
        if kind == 'exp03_h11_park_confirmed':
            parked[row['robot'], row['token']] = row['sim']
        elif kind == 'exp03_h11_lease_acquired':
            key = row['robot'], row['token']
            if key in parked:
                parked_wait[':'.join(map(str, key))] = row['sim'] - parked[key]
            admitted[row['lease_id']] = row['sim']
    holds = {row['lease_id']: row['sim'] - admitted[row['lease_id']]
             for row in events if row['kind'] == 'exp03_h11_lease_released' and row['lease_id'] in admitted}
    releases = []
    history = {}
    if nav and admitted:
        registry = read(case / 'a0-direct-safety.json')['registry']
        cutoff = min(report['window_g'][1], report['window_g'][0] + report['run_result']['sim_elapsed'])
        history = nav_history(events, actions, registry, drives, cutoff)
    if nav and counts['lease_released']:
        tracks = observer_tracks(case, report)
        radius = config['bound']['body_radius_m'] + config['bound']['stop_travel_m']
    for row in events:
        if row['kind'] != 'exp03_h11_lease_released':
            continue
        if nav:
            releases.append(nav_release(row, history, door, tracks, radius,
                                        report['analysis_parameters']['model_gap']))
            continue
        robot, uuid, lease = row['robot'], row['uuid'], row['lease_id']
        records = [event for event in child_events.get(uuid, ())
                   if (event['robot'], event['token'], event['lease_id'], event['phase'])
                   == (robot, row['token'], lease, 'crossing')]
        ack = {event['evidence_kind'] for event in records
               if event['kind'].endswith('_a0_ack') and event['disposition'] == 'accepted'}
        result = [event['sim'] for event in records
                  if event['kind'].endswith('_result') and event['raw_status'] == 4]
        accept = [event['sim'] for event in records if event['kind'].endswith('_response')
                  and event['accepted'] and event['accepted_uuid'] == uuid]
        model_intervals = (door or {}).get('base_in_region', {}).get(robot, {}).get('intervals_g', ())
        grant = admitted.get(lease)
        physically_observed = grant is not None and any(
            grant <= first < last <= row['sim'] for first, last in model_intervals)
        driven = bool(accept and result and any(accept[0] <= g <= result[0]
                                                for g in forwarded.get((robot, uuid), ())))
        releases.append(dict(robot=robot, token=row['token'], uuid=uuid, lease=lease,
                             acquired_g=grant, released_g=row['sim'],
                             runtime_crossed=row['crossed'], accept_g=accept, result_g=result,
                             a0_ack=sorted(ack), forwarded_same_uuid=driven,
                             independent_body_entered_and_exited=physically_observed,
                             clear_samples=row['clear_samples'],
                             verified_crossing=bool(row['crossed'] and accept and result and driven
                                                    and physically_observed
                                                    and {'request', 'response', 'result'} <= ack)))
    return dict(**({'nav_actions': list(history.values())} if nav else {}),
                events=dict(counts), parked_wait_sim_s=parked_wait, lease_hold_sim_s=holds,
                releases=releases, verified_crossings=sum(r['verified_crossing'] for r in releases),
                deferrals=dict(Counter(row.get('reason') for row in events
                                       if row['kind'] == 'exp03_h11_intent' and row['disposition'] == 'defer')))


def arm(case, navigation, coverage, config=None):
    report = read(navigation)
    q = report['qualification']
    full = all(q[key] for key in ('autonomy_started', 'original_post_exit_qualified',
                                 'full_window_clock', 'paired_model_coverage', 'observer_closed'))
    metrics, points = coverage_metrics(coverage, full)
    door = report['resource_evidence'].get('H1.1')
    with (case / 'controller/allocation-events.jsonl').open() as stream:
        journal = [json.loads(line) for line in stream
                   if '"exp03_h11_' in line or '"exp03_exploration_child_' in line
                   or '"rl_actual_nav2_goal_' in line]
    with (case / 'drive_diagnostics.csv').open() as stream:
        drive = drive_metrics(journal, csv.DictReader(stream), report['window_g'])
    return dict(case=str(case), full_window=full, coverage=metrics,
                motion_m={r: v.get('measured_path_length_m') for r, v in report['robot_motion'].items()},
                minimum_base_clearance_m=min((v['minimum_base_clearance_m'] for v in report['pair_proximity'].values()
                                              if v.get('minimum_base_clearance_m') is not None), default=None),
                contact=dict(ros_qualified=q['eligible_for_monitored_stream_comparison'],
                             ros=report['contact']['model_event_counts'],
                             native_qualified=q['eligible_for_native_stream_comparison'],
                             native=report['native_contact']['observed_non_ground_episodes']),
                drive=drive, door=door, coordination=coordination(case, door, report, config or {}, journal)), points


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for label in ('baseline', 'candidate'):
        for suffix in ('case', 'navigation', 'coverage'):
            p.add_argument(f'--{label}-{suffix}', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    settings = ('world_sha256', 'common_start_xy_yaw', 'fixed_seeds')
    a, b = [read(case.parent / 'ready' / f'{case.name}.json') for case in
            (args.baseline_case, args.candidate_case)]
    if any(a[key] != b[key] for key in settings):
        p.error('The pair must preserve the Rooms world, spawns, and seeds')
    if b['exp03_rooms']['mode'] != 'exploration':
        p.error('The candidate must be an exploration case')
    p_ar, p_xy = arm(args.baseline_case, args.baseline_navigation, args.baseline_coverage)
    config = b['exp03_rooms']
    p_br, p_yz = arm(args.candidate_case, args.candidate_navigation, args.candidate_coverage, config)
    p_br['execution'] = config.get('execution', 'follow_path')
    if 'pocket_exit' in config:
        p_br['pocket_exit'] = config['pocket_exit']
    args.output.mkdir(parents=True)
    (args.output / 'comparison.json').write_text(json.dumps(dict(
        scope='One same-world, same-start and same-seed Rooms comparison',
        max_auc_hold_sim_s=MAX_HOLD, baseline=p_ar, rooms_h11=p_br),
        ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.0, 3.9), layout='constrained')
    for label, series in (('s04r07 baseline', p_xy), ('Rooms H1.1 ' + p_br['execution'] + (' + continuation' if 'pocket_exit' in config else ''), p_yz)):
        if series:
            ax.step(*zip(*series), where='post', label=label)
    ax.axhline(.95, color='.4', linestyle='--', label='T95')
    ax.set(xlabel='Simulation seconds since autonomy', ylabel='Quality-valid central coverage',
           xlim=(0, HORIZON), ylim=(0, 1.01))
    ax.grid(alpha=.2)
    ax.legend()
    fig.savefig(args.output / 'coverage.png', dpi=170)
    plt.close(fig)


if __name__ == '__main__':
    main()
