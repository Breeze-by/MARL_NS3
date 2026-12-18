#!/usr/bin/env python3
"""Seal a Rooms H1.1 calibration or exploration case in the original A0 runner."""

import argparse
import json
from pathlib import Path
import re
import sys
from unittest.mock import patch

from follow_path_prepare import make_shims, run

sys.path.insert(0, str(run.REPO))
from tools.exp03.rooms_config import LAUNCHER, VERSION


CODE = Path(__file__).resolve().parent


def prepare(args):
    workorder = json.loads(args.workorder.read_text())
    config = workorder['rooms']
    mode = config['mode']
    if (config['version'] != VERSION or mode not in ('calibration', 'exploration')
            or workorder['mode'] != ('exploration' if mode == 'exploration' else 'fixed')):
        raise ValueError('Specify a matching sealed Rooms H1.1 workorder mode')
    if mode == 'exploration':
        calibration_path = (run.REPO / config['calibration_report']).resolve()
        calibration_path.relative_to(run.REPO / 'local-runs')
        calibration = json.loads(calibration_path.read_text())
        if calibration['status'] != 'PASS_OBSERVED' or calibration['resource'] != 'H1.1':
            raise ValueError('Rooms exploration requires a passed H1.1 calibration')
        bound = config['bound']
        settings, speeds = calibration['settings'], calibration['effective_command_limits']
        if (bound['stop_travel_m'] < calibration['peak_timing_screened_excursion_m']
                or bound['body_radius_m'] < .25 + settings['xy_limit']
                or bound['max_sample_age_s'] > settings['pose_age']
                or bound['max_linear_mps'] > speeds['linear_mps']
                or bound['max_angular_radps'] > speeds['angular_radps']):
            raise ValueError('Rooms exploration limits must be covered by the observed calibration')
    sources = [Path(__file__).resolve(), *(CODE / name for name in (
        'rooms_config.py', 'rooms_launch.py', 'exploration_relay.py', 'exploration_fence.py',
        'exploration_segments.py', 'resource_leasing.py'))]
    if mode == 'exploration':
        if config.get('execution') == 'nav_lease':
            sources.append(CODE / 'exploration_nav_lease.py')
        sources.extend(CODE / name for name in (
            'rooms_hq.py', 'exploration_coordinator.py', 'exploration_certificate.py',
            'exploration_children.py', 'exploration_shadow.py',
            'follow_path_dispatch.py', 'follow_path_guard.py', 'follow_path_prepare.py',
            'follow_path_runtime.py', 'follow_path_shim.py', 'follow_path_supervisor.py'))
    bindings = run.file_bindings(sources)
    task = run.REPO / 'local-runs' / args.task
    sealed_path = task / 'prepared' / f'{args.identity}.json'
    save = run.save

    def seal(path, value):
        if path == sealed_path:
            ready = value['ready']
            ready['exp03_rooms'] = config
            ready['exp02']['phase'] = f'exp03_rooms_h11_{mode}'
            ready['exp02']['source_bindings'].update(bindings)
            variant = ready['coordination_variant']
            variant['localization_launcher'] = LAUNCHER
            variant['source_sha256'].update(bindings)
            if mode == 'exploration':
                variant['hq_bootstrap'] = run.relative(CODE / 'rooms_hq.py')
                ready['exp03_follow_path'] = dict(version='exp03-follow-path-runtime-v1',
                                                  entry=run.relative(CODE / 'follow_path_runtime.py'))
            ready['purpose'] = f'EXP-03 Rooms H1.1 {mode}'
            ready['formal_checkpoint']['scope'] = 'Single released ROS-direct A0 Rooms H1.1 run'
        save(path, value)

    shims = make_shims if mode == 'exploration' else run.make_shims
    with patch.object(run, 'save', side_effect=seal), patch.object(run, 'make_shims', side_effect=shims):
        run.prepare(args, task)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', required=True)
    parser.add_argument('identity')
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--workorder', type=Path, required=True)
    parser.add_argument('--session', type=int, required=True)
    parser.add_argument('--native-seed', type=int, required=True)
    parser.add_argument('--physics-seed', type=int)
    parser.add_argument('--native-contacts', action='store_true')
    args = parser.parse_args()
    if not all(re.fullmatch('[a-z][a-z0-9-]{1,15}', value) for value in (args.task, args.identity)):
        parser.error('Use short task-owned IDs for the native Unix socket path')
    prepare(args)


if __name__ == '__main__':
    main()
