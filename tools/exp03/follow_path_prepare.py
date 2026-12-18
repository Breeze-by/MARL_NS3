#!/usr/bin/env python3
"""Seal a one-shot direct FollowPath workorder using the original A0 runner."""

import argparse
import json
from pathlib import Path
import re
import shutil
import sys
from unittest.mock import patch

import prepare as resource_prepare


run = resource_prepare.run
CODE = Path(__file__).resolve().parent


def make_shims(task):
    directory = task / 'shim'
    directory.mkdir(exist_ok=True)
    source = CODE / 'follow_path_shim.py'
    baseline = run.CODE / 'runtime_shim.py'
    pairs = [('_exp02_runtime.py', baseline), *[(name, source) for name in ('bwrap', 'python3', 'ros2')]]
    for name, file in pairs:
        target = directory / name
        if not target.exists():
            shutil.copyfile(file, target)
            target.chmod(0o755)
        elif target.read_bytes() != file.read_bytes():
            raise RuntimeError(f'Sealed task shim has different contents: {target}')
    return [directory / name for name, _ in pairs]


def prepare(args):
    sys.path.insert(0, str(run.REPO))
    from tools.exp03.follow_path_dispatch import load_profile

    workorder = json.loads(args.workorder.read_text())
    load_profile(workorder)
    entry = CODE / 'follow_path_dispatch.py'
    bridge = CODE / 'follow_path_runtime.py'
    sources = [Path(__file__).resolve(), entry, bridge, CODE / 'follow_path_guard.py',
               CODE / 'follow_path_supervisor.py', CODE / 'follow_path_shim.py',
               CODE / 'follow_path_workorder.py', run.CODE / 'runtime_shim.py']
    if 'follow_path_fault' in workorder:
        from tools.exp03.follow_path_fault import load_profile as load_fault_profile
        load_fault_profile(workorder)
        entry = CODE / 'follow_path_fault.py'
        sources.append(entry)
    bindings = run.file_bindings(sources)
    save = run.save
    sealed_path = run.REPO / 'local-runs' / args.task / 'prepared' / f'{args.identity}.json'

    def seal(path, value):
        if path == sealed_path:
            ready = value['ready']
            variant = ready['coordination_variant']
            variant['hq_bootstrap'] = run.relative(entry)
            variant['source_sha256'].update(bindings)
            ready['exp02']['source_bindings'].update(bindings)
            ready['exp02']['phase'] = 'exp03_follow_path_coordination_pilot'
            ready['exp03_follow_path'] = dict(version='exp03-follow-path-runtime-v1', entry=run.relative(bridge))
            ready['exp03']['purpose'] = 'direct FollowPath resource execution pilot'
            ready['purpose'] = 'EXP-03 fixed-task ROS-A0 direct FollowPath pilot'
            ready['formal_checkpoint']['scope'] = 'Single-use EXP-03 FollowPath pilot through the A0 case runner'
        save(path, value)

    with patch.object(run, 'make_shims', side_effect=make_shims), patch.object(run, 'save', side_effect=seal):
        resource_prepare.prepare(args)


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
