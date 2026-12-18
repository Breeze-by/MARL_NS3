#!/usr/bin/env python3
"""Evaluate an isolated Rooms H1.1 stop calibration from closed records.

Reads the sealed READY/workorder and original exploration-relay.jsonl.
exp03-rooms-calibration-v1 uses relay_start, trial_start/stop/end, optional
pose, and relay_end. g is ROS simulation seconds; mono_ns is host monotonic
nanoseconds. The earlier exp03_h11_calibration_stop form uses stop_id,
odom_g and monotonic wall_ns for the same fields.
Sealed straight-assay profiles require matching relay stimulus metadata,
straight-assay command provenance and an isolation check against actual
Nav2 requests in the original allocation journal.
The relay event is the trigger-time witness, and the fresh driver-consumed
zero is established independently. Parallel lane trials are evaluated per
robot. A relay fault, deadline stop, or missing planned stop cannot pass.

The frozen observer's ModelStates has no source stamp. Here /clock receipt
tags are used, with an explicit simulation-time alignment allowance and a
between-sample allowance based on declared speed budgets. The reported
screening margin is conditional on those budgets, and is not a certified
physical bound. The historical central pose stream is XY corroboration only.
"""

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import csv
from itertools import pairwise
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT/'workspace/src/multi_robot_exploration'))

from tools.exp02.analyze import angle, jsonl, native_contact_summary, time_tag
from tools.exp03.exploration_segments import BOUNDS, FRAME, RESOURCE, ROBOTS

RELAY_PREFIX = 'exp03_h11_'
RELAY_SCHEMA = 'exp03-rooms-calibration-v1'
STRAIGHT_ASSAY = 'exp03-straight-assay-v1'
REFERENCE = ROOT / 'local-runs/e02/s04r07'
NS = 10**9
WHEEL_SEPARATION_M = .287
STEADY_S = .40
DWELL_S = .75
POST_S = 3.
QUIET = (.01, .03, .02)  # Truth linear/ang speed and individual measured wheel m/s.
EPS = 1e-8


def finite(*values):
    return all(type(v) in (int, float) and math.isfinite(v) for v in values)


def need(ok, message):
    if not ok:
        raise ValueError(message)


def distance_rect(xy, box):
    return math.hypot(*(max(box[i]-xy[i], xy[i]-box[i+2], 0.) for i in (0, 1)))


def max_gap(values):
    return max((b-a for a, b in pairwise(values)), default=0.)


def window(rows, lo, hi):
    return [r for r in rows if lo-EPS <= r['g'] <= hi+EPS]


def cover(rows, lo, hi, gap, label):
    result = window(rows, lo, hi)
    need(len(result) >= 2 and max_gap([lo, *(r['g'] for r in result), hi]) <= gap+EPS,
         f'{label}: incomplete coverage G{lo:.3f}–{hi:.3f}')
    return result


def coordinates(state):
    xy = tuple(state['position'][:2])
    rotation = state['orientation']
    need(len(rotation) == 4 and finite(*rotation)
         and math.isclose(math.hypot(*rotation), 1., abs_tol=.01), 'invalid independent model orientation')
    yaw = angle(rotation)
    vx, vy = state['linear'][:2]
    wz = state['angular'][2]
    need(len(xy) == 2 and finite(*xy, yaw, vx, vy, wz), 'nonfinite independent model state')
    return dict(xy=xy, yaw=yaw, speed=math.hypot(vx, vy),
                forward=vx*math.cos(yaw)+vy*math.sin(yaw), wz=wz)


def observe(path, args):
    clock, truth, contacts, commands = [], defaultdict(list), [], defaultdict(list)
    starts = ends = 0
    last_mono = 0
    kind = None
    for row in jsonl(path):
        kind, mono = row['kind'], row['rx_mono_ns']
        need(type(mono) is int and mono >= last_mono, f'{path}: observer receipt order/reset')
        last_mono = mono
        if kind == 'observer_ready':
            starts += 1
        elif kind == 'observer_end':
            ends += 1
            need(not row.get('error'), f'{path}: observer error {row.get("error")}')
        elif kind == 'observer_qos_event' and row.get('event') == 'incompatible_qos':
            if row['topic'] in ('/clock', '/gazebo/model_states') or row['topic'].endswith(('/cmd_vel', '/contacts')):
                raise ValueError(f'{path}: incompatible QoS on {row["topic"]}')
        elif kind == 'clock':
            g = row['sim_ns']/NS
            need(not clock or g >= clock[-1]['g'], f'{path}: /clock reset')
            if not clock or g > clock[-1]['g']:
                clock.append(dict(g=g, mono_ns=mono, wall=row['rx_wall_ns']/NS))
        elif kind in ('model_states', 'contacts', 'cmd_vel'):
            g = time_tag(row, args.max_wall_clock_gap)
            if g is None:
                # The coverage checks below cannot count these samples.
                continue
            if kind == 'model_states':
                world = {bot: coordinates(state) for bot, state in row['models'].items() if bot in ROBOTS}
                for bot, state in world.items():
                    peer_gap = min((math.dist(state['xy'], other['xy']) for peer, other in world.items()
                                    if peer != bot), default=None)
                    truth[bot].append(dict(g=g, peer_gap=peer_gap, **state))
            elif kind == 'contacts':
                contacts.append(dict(g=g, robot=row['robot'], states=row['states'], seq=row['seq']))
            elif row['robot'] in ROBOTS:
                value = (row['linear'][0], row['angular'][2])
                need(finite(*value), f'{path}: nonfinite observed command')
                commands[row['robot']].append(dict(g=g, cmd=value))
    need(starts == ends == 1 and kind == 'observer_end' and len(clock) >= 2,
         f'{path}: expected one closed observer epoch')
    for rows in (*truth.values(), *commands.values()):
        need(all(a['g'] <= b['g'] for a, b in pairwise(rows)), f'{path}: stream stamps regressed')
    return clock, truth, contacts, commands


def sealed_profile(path, run):
    ready = json.loads(path.read_text())
    order = json.loads((ROOT / ready['exp02']['workorder']).read_text())
    profile = ready['exp03_rooms']
    need((ROOT / ready['case_relative_phase']).resolve() == run.resolve()
         and order['rooms'] == profile and profile['mode'] == 'calibration'
         and profile['version'] == 'exp03-rooms-h11-v1', 'wrong READY or Rooms calibration workorder')
    specs = {s['id']: s for s in profile['stops']}
    need(specs and len(specs) == len(profile['stops'])
         and len({s['robot'] for s in specs.values()}) == len(specs), 'invalid planned Rooms stops')
    placeholder = None
    if 'stimulus' in profile:
        stimulus = profile['stimulus']
        need(isinstance(stimulus, dict) and set(stimulus) == {'version', 'speed_mps', 'starts_g'}
             and stimulus['version'] == STRAIGHT_ASSAY and finite(stimulus['speed_mps'])
             and 0 < stimulus['speed_mps'] <= profile['bound']['max_linear_mps'],
             'invalid sealed straight-assay stimulus')
        starts = stimulus['starts_g']
        need(isinstance(starts, dict) and starts.keys() == {s['robot'] for s in specs.values()}
             and all(finite(start) for start in starts.values()), 'straight-assay starts differ from planned robots')
        goals = order['goals']
        need(order['mode'] == 'fixed' and len(goals) == 1 and goals[0]['release_g'] == 135
             and goals[0]['robot'] in ROBOTS and finite(goals[0]['x'], goals[0]['y']),
             'straight assay requires one G135 fixed-goal placeholder')
        placeholder = goals[0]
        lo, hi = order['window_g']
        for spec in sorted(specs.values(), key=lambda s: starts[s['robot']]):
            start, earliest, latest = starts[spec['robot']], spec['earliest_g'], spec['latest_g']
            need(lo <= start < earliest <= latest and latest+POST_S < placeholder['release_g'] <= hi
                 and 0 < spec['trigger_mps'] <= stimulus['speed_mps'],
                 f'{spec["id"]}: invalid or overlapping sealed straight-assay window')
            lo = latest+POST_S
    return str(ready['network']['session_id']), profile, specs, placeholder


def relay_log(path, case_id, session_id, profile, specs):
    stops, poses = {}, defaultdict(list)
    last_g, last_mono, last_kind = -1., 0, None
    graphs = defaultdict(list)
    faults = []
    begins, ends = {}, {}
    legacy = None
    aliases = dict(relay_start='started', relay_end='ended', trial_stop='calibration_stop',
                   trial_missed='calibration_stop', relay_fault='fault')
    for index, row in enumerate(jsonl(path)):
        prefixed = row['kind'].startswith(RELAY_PREFIX)
        if index == 0:
            legacy = prefixed
        raw = row['kind'].removeprefix(RELAY_PREFIX)
        kind, g, mono = aliases.get(raw, raw), row['g'], row['wall_ns' if legacy else 'mono_ns']
        need(prefixed == legacy and (legacy or row['run_id'] == case_id)
             and str(row['session_id']) == session_id
             and type(mono) is int and mono > 0 and mono >= last_mono
             and (g is None and last_g < 0 or finite(g) and g >= last_g),
             f'{path}: mixed relay identity or time regression')
        need(last_kind not in ('ended', 'finished') and ((kind == 'started') == (index == 0)),
             f'{path}: relay restart or unclosed/extra lifecycle')
        if g is not None:
            last_g = g
        last_mono, last_kind = mono, kind
        if kind == 'started':
            need((legacy or row['schema'] == RELAY_SCHEMA)
                 and set(row['stops']) == {s['robot'] for s in specs.values()}
                 and list(row['assay_bounds']) == profile['assay_bounds'] and
                 row['binding'] == profile['bound']['binding'], f'{path}: relay differs from sealed profile')
            need(row.get('stimulus') == profile.get('stimulus') and
                 (not legacy or 'stimulus' not in profile), f'{path}: relay stimulus differs from sealed profile')
        elif kind == 'fault' or kind == 'drive' and row.get('reason') == 'a0_fault':
            faults.append(dict(g=g, robot=row.get('robot'), reason=row.get('reason')))
        elif kind == 'graph':
            graphs[row['robot']].append(row)
        elif kind in ('trial_start', 'calibration_stop', 'trial_end'):
            ident = row['stop_id' if legacy else 'trial_id']
            target = {'trial_start': begins, 'calibration_stop': stops, 'trial_end': ends}[kind]
            need(finite(g) and ident in specs and ident not in target and row['robot'] == specs[ident]['robot'],
                 f'{path}: unexpected or duplicate trial transition')
            if kind == 'trial_start':
                need(ident not in stops and row['mode'] == 'deny', f'{path}: unexpected trial start')
            elif kind == 'trial_end':
                need(ident in stops and g > stops[ident]['g'], f'{path}: trial ended before its stop')
            target[ident] = dict(row, wall_ns=mono)
            if kind == 'calibration_stop' and not legacy:
                need(raw == 'trial_missed' or ident in begins, f'{path}: stop before trial start')
                target[ident]['odom_g'] = row.get('pose_g')
        elif kind in ('pose', 'calibration_pose'):
            frame, xy, stamp, yaw = (row.get(k) for k in ('frame', 'xy', 'pose_g', 'yaw'))
            need(frame == FRAME and isinstance(xy, list) and len(xy) == 2
                 and finite(stamp, *xy, yaw, g) and 0 <= stamp <= g+EPS, f'{path}: invalid localization sample')
            poses[row['robot']].append(row)
    need(last_kind in ('ended', 'finished') and last_g >= 0, f'{path}: missing closed relay epoch')
    return stops, poses, graphs, faults, last_g, legacy, begins, ends


def driver_rows(path):
    result = defaultdict(list)
    with path.open(newline='') as stream:
        for raw in csv.DictReader(stream):
            bot = raw['robot']
            if bot not in ROBOTS:
                continue
            def val(key):
                number = float(raw[key])
                need(math.isfinite(number), f'{path}: nonfinite {key}')
                return number
            row = dict(g=val('driver_sim'), rx=val('rx_sim'), seq=val('consumed_seq'), wall=val('wall_unix'),
                       cmd=(val('target_x'), val('target_rot')),
                       wheels=(val('measured_left_mps'), val('measured_right_mps')))
            prior = result[bot][-1] if result[bot] else None
            need(val('state_sync') == 1 and row['seq'].is_integer()
                 and (prior is None or (row['g'] > prior['g'] and row['seq'] >= prior['seq']
                      and row['rx'] >= prior['rx'] and
                      (row['seq'] > prior['seq'] or (row['rx'], row['cmd']) == (prior['rx'], prior['cmd'])))),
                 f'{path}: {bot} driver reset, duplicate update, or inconsistent consumed sequence')
            result[bot].append(row)
    return result


def binding(run, reference):
    for name in ('effective_world.sdf', 'effective_contact_robot.sdf'):
        need((run/name).read_bytes() == (reference/name).read_bytes(), f'{name} differs from Rooms reference')
    current, archived = (json.loads((path/'loaded-driver.json').read_text()) for path in (run, reference))
    need(all(current.get(k) and current[k] == archived.get(k) for k in ('library', 'sha256'))
         and current['library'].endswith('/libbase01_diff_drive.so'), 'loaded driver identity differs')
    return dict(reference=str(reference), effective_world_and_robot_byte_equal=True,
                driver_library=current['library'], driver_sha256_from_loaded_witness=current['sha256'])


def wall_boxes(path):
    walls = []
    for link in ET.parse(path).findall("./world/model[@name='my_floor']/link"):
        x, y, _, roll, pitch, yaw = map(float, link.findtext('pose').split())
        sx, sy, _ = map(float, link.findtext('collision/geometry/box/size').split())
        need(roll == pitch == yaw == 0 and link.find('collision/pose') is None, 'unexpected Rooms wall pose')
        walls.append((x-sx/2, y-sy/2, x+sx/2, y+sy/2))
    need(walls, 'missing Rooms wall boxes')
    return walls


def truth_at(rows, stamps, g, max_model_gap):
    j = bisect_left(stamps, g)
    if j < len(rows) and abs(stamps[j]-g) <= EPS:
        return rows[j]['xy'], rows[j]['yaw'], 0.
    if not 0 < j < len(rows):
        return None
    a, b = rows[j-1:j+1]
    d = b['g']-a['g']
    if not 0 < d <= max_model_gap+EPS:
        return None
    f = (g-a['g'])/d
    xy = tuple(x+(y-x)*f for x, y in zip(a['xy'], b['xy']))
    yaw = a['yaw'] + math.remainder(b['yaw']-a['yaw'], math.tau)*f
    return xy, yaw, 2*f*(1-f)*d


def localization(samples, observed, args, *, near_gate=False):
    matches, unmatched, max_windows = [], 0, {}
    for bot, poses in samples.items():
        rows = observed.get(bot, ())
        stamps = [r['g'] for r in rows]
        for pose in poses:
            g = pose['pose_g']
            point = truth_at(rows, stamps, g, args.model_gap)
            if point is None:
                if not near_gate or distance_rect(pose['xy'], BOUNDS) <= args.local_radius:
                    unmatched += 1
                continue
            xy, yaw, half_gap = point
            if near_gate and distance_rect(xy, BOUNDS) > args.local_radius:
                continue
            mismatch = math.dist(xy, pose['xy'])
            heading = abs(math.remainder(pose['yaw']-yaw, math.tau)) if pose.get('yaw') is not None else None
            sample = dict(robot=bot, g=g, xy_error_m=mismatch, yaw_error_rad=heading,
                          time_allowance_s=half_gap+args.truth_stamp_allowance)
            matches.append(sample)
            max_windows.setdefault(bot, set()).add(g)
    linear_budget, angular_budget = timing_speeds(args)
    headings = [r for r in matches if r['yaw_error_rad'] is not None]
    return dict(samples=len(matches), unmatched=unmatched, distinct_source_samples={
                    bot: len(stamps) for bot, stamps in max_windows.items()},
                peak_xy=max(matches, key=lambda r:r['xy_error_m'], default=None),
                timing_screened_xy_m=max((r['xy_error_m']+linear_budget*r['time_allowance_s']
                                          for r in matches), default=None),
                timing_screened_yaw_rad=max((r['yaw_error_rad']+angular_budget*r['time_allowance_s']
                                             for r in headings), default=None))


def archived_poses(path):
    result = defaultdict(list)
    previous = -1.
    for row in jsonl(path):
        if row.get('ready') is not True:
            continue
        g = row['generated_sim']
        need(finite(g) and g > previous, f'{path}: archived producer time reset')
        previous = g
        for bot, stamp in row['odom_stamps'].items():
            corr, xy = row['correction_stamps'][bot], row['poses'][bot]
            if (bot in ROBOTS and len(xy) == 2 and finite(stamp, corr, *xy)
                    and 0 <= g-stamp <= .25 and abs(corr-stamp) <= .30):
                result[bot].append(dict(pose_g=stamp, xy=xy))
    return result


def timing_speeds(args):
    return args.timing_linear, args.timing_angular


def quiet(row):
    return row['speed'] < QUIET[0] and abs(row['wz']) < QUIET[1]


def wheels_base(wheels):
    left, right = wheels
    return (left+right)/2, (right-left)/WHEEL_SEPARATION_M


def native_window(path, begin, finish):
    evidence = native_contact_summary(path, begin, finish, ROBOTS,
                                      {'chassis_and_separation_validated': False}, .10, .010)
    trace = evidence.get('stamp_trace', {})
    coverage = trace.get('coverage') or {}
    return dict(path=str(path), closed=evidence['closed_witness'],
                window_covered=evidence['whole_stream_window_coverage'],
                unique_source_ticks=coverage.get('unique_source_ticks'),
                max_window_gap_ns=coverage.get('max_window_gap_ns'),
                observed_non_ground_episodes=evidence['observed_non_ground_episodes'])


def straight_start(start, spec, stimulus, clock, args):
    scheduled = stimulus['starts_g'][spec['robot']]
    speed = stimulus['speed_mps']
    need(start is not None, 'missing straight-assay trial start')
    g, command_g = start['g'], start.get('command_g')
    need(start.get('scheduled_start_g', scheduled) == scheduled and finite(g, command_g)
         and command_g == g and scheduled <= g < spec['earliest_g']
         and start.get('command_source') == 'straight_assay'
         and start.get('command') == [speed, 0.], 'straight-assay start differs from sealed slot or command')
    i = bisect_right([r['mono_ns'] for r in clock], start['wall_ns'])-1
    need(i >= 0 and start['wall_ns']-clock[i]['mono_ns'] <= args.max_wall_clock_gap*NS
         and abs(clock[i]['g']-g) <= args.clock_gap+EPS, 'straight-assay start disagrees with independent /clock')
    return dict(scheduled_start_g=scheduled, actual_start_g=g, command_g=command_g,
                command_source='straight_assay', commanded_linear_mps=speed, commanded_angular_radps=0.)


def evaluate_trial(spec, stop, graphs, poses, streams, drives, walls, args, result, *, stimulus=None):
    bot = spec['robot']
    result.update(robot=bot, mode='relay_measured_speed_zero', planned=dict(spec))
    need(stop is not None, 'planned stop absent from relay')
    trip, source_g, threshold = stop['g'], stop.get('odom_g'), spec['trigger_mps']
    begin, finish = trip-STEADY_S, trip+POST_S
    result.update(steady_start_g=begin, trigger_g=trip, required_observation_end_g=finish,
                  trigger_reason=stop['reason'], trigger_measured_mps=stop.get('measured_mps'),
                  trigger_odom_g=source_g, relay_last_forwarded_command=stop.get('command'),
                  relay_last_forwarded_source=stop.get('command_source'))
    clock, truth, contacts, commands = streams
    rows = truth.get(bot, ())
    stamps = [r['g'] for r in rows]
    pre_g = spec['earliest_g']-STEADY_S
    early_drive = window(drives.get(bot, ()), pre_g, trip)
    early_truth = window(rows, pre_g, trip)
    early_topic = window(commands.get(bot, ()), pre_g, trip)
    result['pre_trigger_exposure'] = dict(
        from_g=pre_g, through_g=trip, drive_updates=len(early_drive), truth_frames=len(early_truth),
        nonzero_drive_updates=sum(r['cmd'] != (0., 0.) for r in early_drive),
        nonzero_topic_receipts=sum(r['cmd'] != (0., 0.) for r in early_topic),
        zero_topic_receipts=sum(r['cmd'] == (0., 0.) for r in early_topic),
        peak_truth_speed_mps=max((r['speed'] for r in early_truth), default=None),
        peak_driver_forward_mps=max((wheels_base(r['wheels'])[0] for r in early_drive), default=None))
    fresh_poses = [p for p in poses.get(bot, ()) if begin <= p['g'] <= finish
                   and p['g']-p['pose_g'] <= args.pose_age+EPS]
    result['localization'] = localization({bot: fresh_poses}, truth, args)
    need(stop['reason'] == 'measured_speed', f'no measured-speed stop ({stop["reason"]})')
    need(spec['earliest_g'] <= trip <= spec['latest_g'] and finite(stop.get('measured_mps'), source_g)
         and threshold-EPS <= stop['measured_mps'] <= args.timing_linear+EPS
         and 0 <= trip-source_g <= args.relay_pose_age+EPS, 'invalid measured-speed trigger or source stamp')
    if stimulus is not None or 'command_source' in stop:
        cmd, cmd_g = stop.get('command'), stop.get('command_g')
        source = 'straight_assay' if stimulus is not None else 'smoother'
        source_label = source if stimulus is not None else 'straight smoother'
        need(stop.get('command_source') == source and isinstance(cmd, list) and len(cmd) == 2 and
             finite(cmd_g, *cmd) and 0 <= trip-cmd_g <= args.relay_pose_age+EPS and
             threshold-.01-EPS <= cmd[0] <= args.max_linear+EPS and abs(cmd[1]) <= .10+EPS,
             f'relay trigger lacks a fresh high-speed {source_label} command')
        if stimulus is not None:
            need(cmd == [stimulus['speed_mps'], 0.] and cmd_g >= stimulus['starts_g'][bot]-EPS,
                 'relay stop command differs from sealed straight-assay stimulus')
    need(graphs and graphs[0]['ready'] in (True, False), 'missing relay graph witness')
    graph_at_begin = [r for r in graphs if r['g'] is None or r['g'] <= begin]
    need(graph_at_begin and graph_at_begin[-1]['ready'] is True and
         all(r['ready'] is True for r in graphs if r['g'] is not None and begin < r['g'] <= finish),
         'relay graph not continuously ready within trial')

    for row in window(contacts, begin, finish):
        for contact in row['states']:
            names = (contact['collision1_name'], contact['collision2_name'])
            parts = [name.split('::') for name in names]
            support = {'wheel_left_link', 'wheel_right_link', 'caster_back_left_link', 'caster_back_right_link'}
            if not any('ground_plane' in a and support.intersection(b) for a, b in (parts, parts[::-1])):
                result['contact'] = dict(g=row['g'], names=names, reporter=row['robot'])
                raise ValueError('observed contact outside expected wheel/caster ground support')

    clock_rows = cover(clock, begin, finish, args.clock_gap, '/clock')
    first, last = clock_rows[0], clock_rows[-1]
    result['clock'] = dict(observed_rtf=(last['g']-first['g'])/((last['mono_ns']-first['mono_ns'])/NS),
                           max_progress_wall_gap_s=max_gap([r['mono_ns']/NS for r in clock_rows]))
    need(result['clock']['max_progress_wall_gap_s'] <= args.max_wall_clock_gap+EPS, 'clock pacing stalled')
    clock_monotonic = [r['mono_ns'] for r in clock]
    i = bisect_right(clock_monotonic, stop['wall_ns'])-1
    need(i >= 0 and stop['wall_ns']-clock[i]['mono_ns'] <= args.max_wall_clock_gap*NS
         and abs(clock[i]['g']-trip) <= args.clock_gap+EPS, 'relay stop disagrees with independent /clock')

    model = cover(rows, begin, finish, args.model_gap, 'truth')
    motor = cover(drives.get(bot, ()), begin, finish, args.driver_gap, 'driver')
    if stimulus is not None:
        speed = stimulus['speed_mps']
        start_g = stimulus['starts_g'][bot]
        for signal, skew in ((drives[bot], EPS), (commands.get(bot, ()), args.clock_gap)):
            need(all(r['cmd'] == (0., 0.) or
                     start_g-skew <= r['g'] and r['cmd'] == (speed, 0.)
                     for r in window(signal, min(stimulus['starts_g'].values()), finish)),
                 'nonzero drive command differs from the sealed straight-assay schedule or stimulus')
    raw_contact = [r for r in contacts if r['robot'] == bot]
    contact = cover(sorted(raw_contact, key=lambda r:r['g']), begin, finish, args.model_gap, 'bumper')
    need(all(b['seq'] == a['seq']+1 for a, b in pairwise(sorted(contact, key=lambda r:r['seq']))),
         'bumper sequence is incomplete')
    walls_min = min(distance_rect(r['xy'], wall) for r in model for wall in walls)
    peers_min = min((r['peer_gap'] for r in model if r['peer_gap'] is not None), default=None)
    result.update(min_wall_clearance_m=walls_min, min_peer_center_m=peers_min)
    need(walls_min >= args.wall_clearance and (peers_min is None or peers_min >= args.peer_clearance),
         'insufficient clear-floor or peer clearance')

    drive_clock_wall = [r['wall'] for r in clock]
    need(all(a <= b for a, b in pairwise(drive_clock_wall)), 'observer wall clock regressed')
    for sample in (motor[0], motor[-1]):
        j = bisect_right(drive_clock_wall, sample['wall'])-1
        need(j >= 0 and abs(clock[j]['g']-sample['g']) <= args.clock_gap+args.driver_gap
             and sample['wall']-clock[j]['wall'] <= args.max_wall_clock_gap, 'driver belongs to a different clock epoch')
    steady_motor = cover([r for r in motor if r['g'] < trip-EPS], begin, trip, args.driver_gap, 'steady driver')
    steady_truth = cover([r for r in model if r['g'] < trip-EPS], begin, trip, args.model_gap, 'steady truth')
    command_speeds = [r['cmd'][0] for r in steady_motor]
    result.update(steady_driver_linear_range_mps=[min(command_speeds), max(command_speeds)],
                  steady_truth_min_forward_mps=min(r['forward'] for r in steady_truth))
    result['steady_gate'] = dict(
        consumed_target=min(command_speeds) >= threshold-.01-EPS
        and max(command_speeds)-min(command_speeds) <= .02+EPS
        and all(abs(r['cmd'][1]) <= .10+EPS for r in steady_motor),
        wheels=all(wheels_base(r['wheels'])[0] >= .90*threshold for r in steady_motor),
        chassis=all(r['forward'] >= .90*threshold and abs(r['wz']) <= .15+EPS for r in steady_truth))
    need(all(abs(r['cmd'][0]) <= args.max_linear+EPS and abs(r['cmd'][1]) <= args.max_angular+EPS for r in motor),
         'driver command exceeds declared cap')

    post = [r for r in motor if r['g'] >= trip-EPS]
    zero = next((r for r in post if r['cmd'] == (0., 0.) and r['seq'] > steady_motor[-1]['seq']
                 and r['rx'] >= trip-args.clock_gap), None)
    need(zero, 'no fresh driver-consumed zero')
    result.update(first_consumed_zero_g=zero['g'], zero_receipt_g=zero['rx'],
                  zero_consumed_seq=int(zero['seq']), trigger_to_zero_s=zero['g']-trip)
    need(zero['g']-trip <= args.zero_deadline+EPS, 'driver zero missed its deadline')
    need(all(r['cmd'] == (0., 0.) for r in drives[bot] if r['g'] >= zero['g']),
         'nonzero consumed after first zero')
    # Twist is headerless. Check the independent topic and driver in their
    # own timelines, allowing one clock tick of cross-observer ordering.
    topic = window(commands.get(bot, ()), trip-args.clock_gap, finish)
    need(any(r['cmd'] == (0., 0.) and r['g'] <= zero['g']+args.clock_gap for r in topic),
         'no independent zero receipt near driver consumption')
    need(not any(r['cmd'] != (0., 0.) and r['g'] > zero['g']+args.clock_gap for r in commands.get(bot, ())),
         'nonzero observed on drive topic after zero')

    last_motion = max((r['g'] for r in model if not quiet(r)), default=zero['g'])
    last_wheel = max((r['g'] for r in post if max(map(abs, r['wheels'])) >= QUIET[2]), default=zero['g'])
    settled = next((r for r in model if r['g'] > max(last_motion, last_wheel, zero['g'])), None)
    need(settled and model[-1]['g']-settled['g'] >= DWELL_S-EPS
         and motor[-1]['g']-settled['g'] >= DWELL_S-EPS, 'no sustained wheel/chassis standstill')
    result.update(standstill_g=settled['g'], trigger_to_standstill_s=settled['g']-trip,
                  observed_quiet_dwell_s=min(model[-1]['g'], motor[-1]['g'])-settled['g'])

    anchor_g = min(trip-args.pose_age, source_g)
    point = truth_at(rows, stamps, anchor_g, args.model_gap)
    trigger_point = truth_at(rows, stamps, trip, args.model_gap)
    source_point = truth_at(rows, stamps, source_g, args.model_gap)
    need(point is not None and trigger_point is not None and source_point is not None,
         'missing bracketing truth at pose-age/trigger anchors')
    corridor = cover(model, anchor_g, finish, args.model_gap, 'post-anchor truth')
    anchors = [(anchor_g, point[0]), (trip, trigger_point[0]), (source_g, source_point[0]),
               *((r['g'], r['xy']) for r in corridor if r['g'] <= trip)]
    travel = max(math.dist(xy, r['xy']) for g, xy in anchors for r in corridor if r['g'] >= g)
    trigger_travel = max(math.dist(trigger_point[0], r['xy']) for r in corridor if r['g'] >= trip)
    source_travel = max(math.dist(source_point[0], r['xy']) for r in corridor if r['g'] >= source_g)
    tail_gap = max_gap([anchor_g, *(r['g'] for r in corridor), finish])
    # Bound the sample contribution with explicit speed assumptions. The
    # endpoint gaps can be one-sided, so use the whole largest gap.
    time_padding = max(point[2], source_point[2], trigger_point[2], tail_gap/2) + tail_gap/2
    time_padding += 2*args.truth_stamp_allowance
    sin_yaw, cos_yaw = math.sin(trigger_point[1]), math.cos(trigger_point[1])
    lateral = max(abs(-sin_yaw*(r['xy'][0]-trigger_point[0][0]) + cos_yaw*(r['xy'][1]-trigger_point[0][1]))
                  for r in corridor if r['g'] >= trip)
    result.update(oldest_allowed_pose_g=anchor_g, sampled_max_excursion_m=travel,
                  sampled_max_excursion_from_trigger_m=trigger_travel,
                  sampled_max_excursion_from_relay_odom_stamp_m=source_travel,
                  sampled_max_lateral_from_trigger_m=lateral, max_truth_sample_gap_s=tail_gap,
                  finite_sampling_allowance_s=time_padding, finite_sampling_allowance_m=args.timing_linear*time_padding,
                  timing_screened_excursion_m=travel+args.timing_linear*time_padding,
                  observed_peak_speed_mps=max(r['speed'] for r in model),
                  observed_peak_turn_radps=max(abs(r['wz']) for r in model))
    need(result['observed_peak_speed_mps'] <= args.timing_linear+EPS
         and result['observed_peak_turn_radps'] <= args.timing_angular+EPS, 'truth exceeds timing speed assumptions')
    need(all(result['steady_gate'].values()), 'high straight speed not sustained in consumed command, wheels and chassis')
    need(result['timing_screened_excursion_m'] <= args.travel_limit+EPS, 'stop excursion exceeds screening limit')

def evaluate(args, output):
    session_id, profile, specs, placeholder = sealed_profile(args.ready, args.run)
    stimulus = profile.get('stimulus')
    args.relay_pose_age = profile['bound']['max_sample_age_s']
    args.max_linear = min(args.max_linear, profile['bound']['max_linear_mps'])
    args.max_angular = min(args.max_angular, profile['bound']['max_angular_radps'])
    output.update(session_id=session_id, ready=str(args.ready),
                  relay_pose_max_age_s=args.relay_pose_age, planned_stops=list(specs),
                  effective_command_limits=dict(linear_mps=args.max_linear, angular_radps=args.max_angular))
    if stimulus is not None:
        output['straight_assay_stimulus'] = stimulus
        need(stimulus['speed_mps'] <= args.max_linear, 'sealed straight-assay command exceeds effective cap')
    stops, poses, graphs, faults, relay_end_g, legacy, begins, ends = relay_log(
        args.relay, args.run.name, session_id, profile, specs)
    output.update(relay_faults=faults, relay_end_g=relay_end_g,
                  relay_schema='exp03_h11_legacy' if legacy else RELAY_SCHEMA,
                  recorded_stops={key: dict(g=r['g'], reason=r['reason']) for key, r in stops.items()},
                  missing_planned_stops=sorted(specs.keys()-stops.keys()),
                  measured_speed_stop_markers=sum(r['reason'] == 'measured_speed' for r in stops.values()))
    allocation = args.run/'controller/allocation-events.jsonl'
    requests_stimulus, journal_through = [], None
    if allocation.is_file():
        attempts, requests = [], 0
        for row in jsonl(allocation):
            g = row.get('sim')
            if stimulus is not None and finite(g):
                journal_through = max(g, journal_through) if journal_through is not None else g
            if row['kind'] == 'exp02_fixed_goal_attempt':
                attempts.append({k: row.get(k) for k in ('sim', 'robot', 'target', 'token', 'allocator_rejection')})
            elif row['kind'] == 'rl_actual_nav2_goal_request':
                requests += 1
                if stimulus is not None:
                    requests_stimulus.append({k: row.get(k) for k in ('sim', 'robot', 'merge_map_target', 'request_uuid')})
        output.update(fixed_goal_attempts=attempts, actual_nav2_requests=requests)
    if stimulus is not None:
        isolated_through = max([s['latest_g']+POST_S for s in specs.values()]
                               + [s['g']+POST_S for s in stops.values()] + [e['g'] for e in ends.values()])
        early_requests = [r for r in requests_stimulus if not finite(r['sim']) or r['sim'] <= isolated_through+EPS]
        isolation = dict(through_g=isolated_through, allocation_journal_through_g=journal_through,
                         early_requests=early_requests, actual_requests=requests_stimulus,
                         allowed_placeholder=dict(robot=placeholder['robot'], release_g=placeholder['release_g'],
                                                  merge_map_target=[placeholder['x'], placeholder['y']]))
        output['straight_assay_nav2_isolation'] = isolation
        need(finite(journal_through) and journal_through >= isolated_through-EPS,
             'original allocation journal does not cover the straight-assay stop evaluation')
        need(not early_requests, 'original Nav2 request before the straight-assay stop evaluation ended')
        need(len(requests_stimulus) <= 1 and all(r['sim'] >= placeholder['release_g']-EPS
             and r['robot'] == placeholder['robot'] and
             r['merge_map_target'] == isolation['allowed_placeholder']['merge_map_target']
             for r in requests_stimulus), 'original Nav2 request differs from the sealed G135 placeholder')
        isolation['pass'] = True
    result_path = args.run/'result.json'
    if result_path.is_file():
        original = json.loads(result_path.read_text())
        output['original_run'] = {k: original.get(k) for k in ('observed_stop', 'end_reason', 'error', 'hazard')}
    output['binding'] = binding(args.run, args.reference)
    walls = wall_boxes(args.reference/'effective_world.sdf')
    streams = observe(args.observer, args)
    native_path = args.observer.with_name(args.observer.stem+'.native.jsonl')
    drives = driver_rows(args.run/'drive_diagnostics.csv')
    output['trials'] = results = {}
    for ident, spec in specs.items():
        result = results[ident] = {}
        try:
            stop = stops.get(ident)
            if stimulus is not None:
                if ident in begins or stop is not None and stop['reason'] == 'measured_speed':
                    result['straight_assay'] = straight_start(begins.get(ident), spec, stimulus, streams[0], args)
                else:
                    result['straight_assay'] = dict(scheduled_start_g=stimulus['starts_g'][spec['robot']],
                                                    actual_start_g=None)
            if stop is not None:
                need(relay_end_g >= stop['g']+POST_S-EPS, 'relay closed before post-stop window')
                if not legacy and stop['reason'] == 'measured_speed':
                    need(ident in begins and begins[ident]['g'] <= stop['g']-STEADY_S+EPS
                         and ident in ends and ends[ident]['g'] >= stop['g']+POST_S-EPS,
                         'relay did not cover steady-start and post-stop trial boundaries')
                if native_path.is_file():
                    native = result['native_contacts'] = native_window(native_path, stop['g']-STEADY_S, stop['g']+POST_S)
                    need(not native['observed_non_ground_episodes'], 'observed non-ground native contact')
            evaluate_trial(spec, stop, graphs.get(spec['robot'], ()), poses, streams, drives, walls, args, result,
                           stimulus=stimulus)
        except ValueError as error:
            result.update(status='FAIL', reason=str(error))
        else:
            result['status'] = 'PASS_OBSERVED'

    if args.archive_observer:
        _, historical_truth, _, _ = observe(args.archive_observer, args)
        historical = localization(archived_poses(args.reference/'peer-keepout.jsonl'), historical_truth,
                                  args, near_gate=True)
        historical.update(scope='S04 central encoder + received SLAM correction XY near H1.1',
                          near_gate_radius_m=args.local_radius, observer=str(args.archive_observer))
        output['archive_near_gate_localization'] = historical
    else:
        historical = {}

    current = [r['localization'] for r in results.values() if 'localization' in r and r['localization']['samples']]
    reports = ([historical] if historical.get('samples') else []) + current
    enough = [r for r in reports if r['unmatched'] == 0 and sum(r['distinct_source_samples'].values()) >= 5]
    output['localization_screen_pass'] = bool(enough) and all(
        r['timing_screened_xy_m'] <= args.xy_limit+EPS
        and (r['timing_screened_yaw_rad'] is None or r['timing_screened_yaw_rad'] <= args.yaw_limit+EPS)
        for r in reports)
    original = output.get('original_run', {})
    output['all_stops_pass'] = (not faults and not original.get('error') and not original.get('hazard')
                                and original.get('observed_stop', True) is not False
                                and all(r['status'] == 'PASS_OBSERVED' for r in results.values()))
    output['peak_timing_screened_excursion_m'] = max(
        (r['timing_screened_excursion_m'] for r in results.values() if 'timing_screened_excursion_m' in r), default=None)
    peak = output['peak_timing_screened_excursion_m']
    output['empirical_radius_screen'] = dict(limit_m=args.travel_limit, qualifying_stops=sum(
        r['status'] == 'PASS_OBSERVED' for r in results.values()), margin_m=args.travel_limit-peak if peak is not None else None)
    output['status'] = ('PASS_OBSERVED' if output['all_stops_pass'] and output['localization_screen_pass'] else 'FAIL')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run', type=Path, required=True, help='closed case directory')
    parser.add_argument('--ready', type=Path, help='default: batch/ready/case.json')
    parser.add_argument('--relay', type=Path, help='default: case/exploration-relay.jsonl')
    parser.add_argument('--observer', type=Path, help='default: batch/observe/case.jsonl')
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    parser.add_argument('--archive-observer', type=Path, default=REFERENCE.parent/'observe/s04r07.jsonl')
    parser.add_argument('--no-archive', action='store_true')
    parser.add_argument('--output', type=Path, help='new JSON summary path (default: stdout)')
    for name, default in (
        ('max-linear', .26), ('max-angular', 1.0), ('timing-linear', .30), ('timing-angular', 1.25),
        ('pose-age', .12), ('clock-gap', .05), ('max-wall-clock-gap', .75), ('model-gap', .16),
        ('driver-gap', .075), ('truth-stamp-allowance', .02), ('zero-deadline', .25),
        ('travel-limit', .12), ('xy-limit', .05), ('yaw-limit', .20), ('wall-clearance', .35),
        ('peer-clearance', .70), ('local-radius', .75),
    ):
        parser.add_argument('--'+name, type=float, default=default)
    args = parser.parse_args()
    args.ready = args.ready or args.run.parent/'ready'/f'{args.run.name}.json'
    args.relay = args.relay or args.run/'exploration-relay.jsonl'
    args.observer = args.observer or args.run.parent/'observe'/f'{args.run.name}.jsonl'
    if args.no_archive:
        args.archive_observer = None
    if args.output is not None and args.output.exists():
        parser.error(f'output already exists: {args.output}')
    fields = {name: value for name, value in vars(args).items() if isinstance(value, float)}
    if not all(finite(value) and value > 0 for value in fields.values()):
        parser.error('all numeric limits and allowances must be finite and positive')
    if args.timing_linear < args.max_linear or args.timing_angular < args.max_angular:
        parser.error('timing speed assumptions must cover proposed caps')
    output = dict(schema='exp03-rooms-calibration-summary-v1', resource=RESOURCE,
                  run=str(args.run), relay=str(args.relay), observer=str(args.observer),
                  settings=fields, status='FAIL', physical_upper_bound_certified=False,
                  contacts_scope='ROS bumper and sampled clear-floor geometry; native stream reported when present',
                  motion_scope='Observed steady forward lane motion and relay-zero stop only',
                  timing_scope='Headerless model receipt /clock plus explicit alignment allowance; timing screen conditional')
    try:
        evaluate(args, output)
    except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
        output['error'] = str(error)
    data = json.dumps(output, indent=2, allow_nan=False)+'\n'
    if args.output is None:
        print(data, end='')
    else:
        try:
            with args.output.open('x') as stream:
                stream.write(data)
        except FileExistsError:
            parser.error(f'output already exists: {args.output}')
    return 0 if output['status'] == 'PASS_OBSERVED' else 1


if __name__ == '__main__':
    sys.exit(main())
