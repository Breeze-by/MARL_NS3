"""Prepare one stage-v2 map and seed pair through the original EXP-02 runner."""

import argparse
import json
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
from unittest.mock import patch

CODE = Path(__file__).resolve().parent
REPO = CODE.parents[1]
sys.path.insert(0, str(REPO))
from tools.exp02 import run


def prepare(args):
    base = REPO / 'local-runs/base26-v2'
    template = base / 'ready' / f'{args.reference}.json'
    reference = json.loads(template.read_text())
    args.scene = base / 'scenes' / template.name
    scene = json.loads(args.scene.read_text())
    if (reference['scene_relative_phase'] != run.relative(args.scene)
            or reference['network']['ros_delay']['condition'] != 'A0'
            or not reference['network']['direct_reference']):
        raise ValueError('Expected the corresponding base26-v2 ROS-direct A0 scene')
    args.physics_seed = None
    args.native_seed = reference['fixed_seeds']['network_seed']
    args.native_contacts = True
    config = dict(reference=args.reference, assignment_variant=args.variant,
                  map=reference['map'], scene_id=scene['id'])
    order = dict(scenario_id=f'EXP05-{args.reference}-{args.variant}', mode='exploration',
                 goals=[], resources=[], exp05_maps=config,
                 scope='Stage-v2 F0+C0 ROS-direct exploration. Vary the assignment rule only.')
    task = REPO / 'local-runs' / args.task
    plan = task / 'prepared' / f'{args.identity}.json'
    hq = CODE / 'maps_hq.py'
    common = REPO / 'workspace/src/multi_robot_exploration/multi_robot_exploration'
    paths = [Path(__file__).resolve(), hq, args.scene, common / 'allocation.py', common / 'joint.py',
             REPO / 'workspace/gz01/headquarters.py', REPO / 'net01/room_coordination/route_admission.py',
             REPO / 'net01/room_coordination/plain_selector.py']
    if args.variant != 'A0':
        paths.extend((CODE / 'rooms_hq.py', CODE / 'assignment.py'))
    bindings = run.file_bindings(paths)
    save = run.save

    def seal(path, value):
        if path == plan:
            ready = value['ready']
            # The generic runner sets map to the scene id; the original runtime
            # map label differs on all three layouts. Retain both identities.
            for key in ('world_sha256', 'common_start_xy_yaw', 'reference', 'fixed_seeds'):
                if ready[key] != reference[key]:
                    raise ValueError(f'EXP-05 differs from {args.reference} in {key}')
            ready.update(map=reference['map'], exp05_maps=config,
                         purpose=f"EXP-05 {args.variant} on {reference['map']} using {args.reference}")
            ready['formal_checkpoint']['scope'] = 'Single-use stage-v2 ROS-A0 F0+C0 assignment comparison'
            ready['exp02']['phase'] = 'exp05_maps_exploration'
            ready['exp02']['source_bindings'].update(bindings)
            coordination = ready['coordination_variant']
            coordination['hq_bootstrap'] = run.relative(hq)
            coordination['source_sha256'].update(bindings)
            if args.variant != 'A0':
                coordination.update(plain_marker='exp05_selector_applied', plain_revision='exp05-f0-c0-v1')
        save(path, value)

    with NamedTemporaryFile('w') as stream, patch.object(run, 'TEMPLATE', template), patch.object(run, 'save', seal):
        json.dump(order, stream)
        stream.flush()
        args.workorder = Path(stream.name)
        run.prepare(args, task)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('identity')
    parser.add_argument('--task', default='e05maps')
    parser.add_argument('--reference', required=True, choices=[f'h{i:02d}' for i in range(1, 10)])
    parser.add_argument('--variant', required=True, choices=('A0','A1','A2','A3'))
    parser.add_argument('--session', type=int, required=True)
    args = parser.parse_args()
    if not all(re.fullmatch('[a-z][a-z0-9-]{1,15}', value) for value in (args.task, args.identity)):
        parser.error('Use short task-owned IDs for the native Unix socket path')
    prepare(args)
