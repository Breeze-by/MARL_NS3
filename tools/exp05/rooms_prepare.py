"""Seal a single EXP-05 Rooms pilot through the original r07/r08 runner."""

import argparse
import json
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
from unittest.mock import patch


CODE = Path(__file__).resolve().parent
REPO = CODE.parents[1]
sys.path[:0] = [str(REPO), str(CODE.parent / 'exp03')]
from tools.exp03 import rooms_prepare


def prepare(args):
    run = rooms_prepare.run
    runs = REPO / 'local-runs'
    template = runs / 'e03fix/transit.json'
    order = json.loads(template.read_text())
    order.update(scenario_id=f'EXP05-rooms-{args.variant}', comparison=['r07', 'r08'],
                 scope='Same Rooms A0 transit conditions as r07/r08, with F0, C0 and only the L6 selector changed.')
    order['rooms']['assignment_variant'] = args.variant
    order['expected_evidence'].append('exp05_selector_action per decision with raw, admitted and conflict data')
    args.scene = runs / 'e02/scenes/s04r07.json'
    args.native_seed = 1794020231
    args.physics_seed = None
    args.native_contacts = True
    sealed = runs / args.task / 'prepared' / f'{args.identity}.json'
    entry = CODE / 'rooms_hq.py'
    bindings = run.file_bindings([Path(__file__).resolve(), entry, CODE / 'assignment.py',
                                  REPO / 'net01/room_coordination/route_admission.py',
                                  REPO / 'workspace/gz01/headquarters.py',
                                  REPO / 'workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py',
                                  REPO / 'workspace/src/multi_robot_exploration/multi_robot_exploration/allocation.py'])
    save = run.save

    def seal(path, value):
        if path == sealed:
            ready = value['ready']
            ready['purpose'] = f'EXP-05 {args.variant} Rooms navigation pilot'
            ready['formal_checkpoint']['scope'] = 'Single-use ROS-A0 F0+C0 L6 comparison with r07/r08'
            ready['exp02']['phase'] = 'exp05_rooms_exploration'
            ready['exp02']['source_bindings'].update(bindings)
            ready['coordination_variant']['hq_bootstrap'] = run.relative(entry)
            ready['coordination_variant']['source_sha256'].update(bindings)
        save(path, value)

    # The runner archives and binds its own per-case copy of the order.
    with NamedTemporaryFile('w') as stream, patch.object(run, 'save', seal):
        json.dump(order, stream)
        stream.flush()
        args.workorder = Path(stream.name)
        rooms_prepare.prepare(args)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('identity')
    parser.add_argument('--task', default='e05pilot')
    parser.add_argument('--variant', required=True, choices=('A1', 'A2', 'A3'))
    parser.add_argument('--session', required=True, type=int)
    args = parser.parse_args()
    if not all(re.fullmatch('[a-z][a-z0-9-]{1,15}', value) for value in (args.task, args.identity)):
        parser.error('Use short task-owned IDs for the native Unix socket path')
    prepare(args)
