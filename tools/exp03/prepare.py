#!/usr/bin/env python3
"""Seal an EXP-03 coordination pilot with the existing A0 case runner."""

import argparse
import json
from pathlib import Path
import re
import sys
from unittest.mock import patch


CODE = Path(__file__).resolve().parent
sys.path.insert(0, str(CODE.parent / 'exp02'))
import run
from resource_leasing import load_profile


def prepare(args):
    task = run.REPO / 'local-runs' / args.task
    workorder = json.loads(args.workorder.read_text())
    entry = CODE / 'resource_bootstrap.py'
    load_profile(workorder)
    sources = [Path(__file__).resolve(), entry, CODE / 'resource_leasing.py',
               run.CODE / 'region_goal_bootstrap.py']
    variant_id = 'C1'
    if 'exp03_discrete_plan' in workorder:
        sources.extend((CODE / 'planning.py', CODE / 'intersection_workorder.py'))
        if workorder['exp03_discrete_plan']['algorithm'] == 'conflict-based-search':
            variant_id = 'C2'
            sources.append(CODE / 'cbs.py')
    if 'exp03_release_changes' in workorder:
        sources.append(CODE / 'counterflow_workorder.py')
    if 'resource_recovery' in workorder:
        if variant_id != 'C1':
            raise ValueError('The staged clearance fixture is a C1 follow-up')
        from recovery_bootstrap import load_profile as load_recovery_profile
        load_recovery_profile(workorder)
        entry = CODE / 'recovery_bootstrap.py'
        sources.append(entry)
    if 'resource_recovery_fault' in workorder:
        from recovery_fault_bootstrap import load_profile as load_fault_profile
        load_fault_profile(workorder)
        entry = CODE / 'recovery_fault_bootstrap.py'
        sources.append(entry)

    relay = run.CODE / 'motion_hold_launch.py'
    if 'motion_holds' in workorder:
        from motion_hold import load_profile as load_motion_profile
        load_motion_profile(workorder)
        sources.extend((relay, run.CODE / 'motion_hold.py'))

    bindings = run.file_bindings(sources)
    save = run.save
    sealed_path = task / 'prepared' / f'{args.identity}.json'

    def seal(path, value):
        if path == sealed_path:
            ready = value['ready']
            variant = ready['coordination_variant']
            variant['hq_bootstrap'] = run.relative(entry)
            if 'motion_holds' in workorder:
                variant['localization_launcher'] = run.relative(relay)
                ready['exp02']['motion_hold_profile'] = workorder['motion_holds']
            variant['source_sha256'].update(bindings)
            ready['exp02']['source_bindings'].update(bindings)
            ready['exp02']['phase'] = 'exp03_fixed_coordination_pilot'
            ready['exp03'] = dict(stage='EXP-03', variant=variant_id, purpose='resource execution pilot',
                                  truth_only_offline=True)
            ready['purpose'] = 'EXP-03 fixed-task ROS-A0 resource coordination pilot'
            ready['formal_checkpoint']['scope'] = 'Single-use EXP-03 pilot through the A0 case runner'
        save(path, value)

    with patch.object(run, 'save', side_effect=seal):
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
