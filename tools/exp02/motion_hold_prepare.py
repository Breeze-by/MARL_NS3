#!/usr/bin/env python3
"""Prepare an EXP-02 A0 case with the isolated diagnostic motion relay."""

import argparse
import json
from pathlib import Path
import re
from unittest.mock import patch

import run
from motion_hold import load_profile


def prepare(args, task):
    workorder = json.loads(args.workorder.read_text())
    load_profile(workorder)
    profile = workorder['motion_holds']
    launcher = run.CODE / 'motion_hold_launch.py'
    sources = run.file_bindings([Path(__file__).resolve(), launcher, run.CODE / 'motion_hold.py'])
    save_original = run.save
    plan_path = task / 'prepared' / f'{args.identity}.json'

    def save_motion_plan(path, data):
        if path == plan_path:
            ready = data['ready']
            variant = ready['coordination_variant']
            variant['localization_launcher'] = run.relative(launcher)
            variant['source_sha256'].update(sources)
            ready['exp02']['source_bindings'].update(sources)
            ready['exp02']['motion_hold_profile'] = profile
            ready['exp02']['phase'] = 'fixed_goal_diagnostic_with_motion_relay'
        save_original(path, data)

    # Attach the opt-in launch binding before the original runner writes its
    # one-shot prepared file. All runtime admission still goes through run.py.
    with patch.object(run, 'save', side_effect=save_motion_plan):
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
    prepare(args, run.REPO / 'local-runs' / args.task)


if __name__ == '__main__':
    main()
