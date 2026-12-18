"""Seal a single EXP-06 F0/C0 map comparison with the original EXP-05 HQ."""

import argparse
import json
from pathlib import Path
import re
import shutil
import sys
from tempfile import NamedTemporaryFile
from unittest.mock import patch

CODE = Path(__file__).resolve().parent
REPO = CODE.parents[1]
sys.path.insert(0, str(REPO))
from tools.exp02 import run


NETWORK_SEED = 2026124100


def prepare(args):
    task = REPO / 'local-runs' / args.task
    key, variant = args.identity[0], 'A' + args.identity[1]
    fixture = task / 'fixtures' / key
    args.scene = fixture / 'scene.json'
    qualification = fixture / 'qualification.json'
    scene = json.loads(args.scene.read_text())
    checked = json.loads(qualification.read_text())
    starts = [[r[k] for k in ('x', 'y', 'yaw')] for r in scene['robots']]
    if (not checked['qualified'] or checked['scene_relative_phase'] != run.relative(args.scene)
            or checked['starts'] != starts or checked['physics_seed'] != scene['physics_seed']
            or checked['world_relative_phase'] != scene['world_relative_phase']
            or checked['reference_cells'] != round(scene['reference_area_m2'] / .0025)):
        raise ValueError('The EXP-06 fixture does not match its qualification')
    # Preserve the fixture physics seed. The original launcher defaults both
    # optional rotation_shim and peer_timing keys to False for ps25.p04.
    args.physics_seed = None
    args.native_seed = NETWORK_SEED
    args.native_contacts = True
    config = dict(reference=key, assignment_variant=variant, map=scene['id'], scene_id=scene['id'])
    order = dict(scenario_id=f'EXP06-{key}-{variant}', mode='exploration', goals=[], resources=[],
                 exp05_maps=config, scope='Single-seed F0+C0 comparison on a qualified EXP-06 map.')
    plan = task / 'prepared' / f'{args.identity}.json'
    exp05 = CODE.parent / 'exp05'
    hq = exp05 / 'maps_hq.py'
    sources = [Path(__file__).resolve(), hq]
    if variant == 'A2':
        sources.extend([exp05 / 'rooms_hq.py', exp05 / 'assignment.py'])
    common = REPO / 'workspace/src/multi_robot_exploration/multi_robot_exploration'
    bindings = run.file_bindings([*sources, args.scene, qualification, common / 'allocation.py',
                                  common / 'joint.py', REPO / 'workspace/gz01/headquarters.py',
                                  REPO / 'net01/room_coordination/route_admission.py',
                                  REPO / 'net01/room_coordination/plain_selector.py'])
    save = run.save

    def seal(path, value):
        if path == plan:
            ready = value['ready']
            if ready['world_sha256'] != scene['world_sha256']:
                raise ValueError('Qualified world changed before sealing')
            ready.update(exp05_maps=config, purpose=f"EXP-06 {variant} on {scene['id']}")
            ready['formal_checkpoint']['scope'] = 'Single-use ROS-A0 F0+C0 map comparison'
            ready['exp02']['phase'] = 'exp06_maps_exploration'
            ready['exp02']['source_bindings'].update(bindings)
            coordination = ready['coordination_variant']
            coordination['hq_bootstrap'] = run.relative(hq)
            coordination['source_sha256'].update(bindings)
            if variant == 'A2':
                coordination.update(plain_marker='exp05_selector_applied', plain_revision='exp05-f0-c0-v1')
            # The original runner separately archives only its own EXP-02 files.
            for source in sources:
                destination = task / f'{args.identity}-src' / source.relative_to(REPO)
                destination.parent.mkdir(exist_ok=True, parents=True)
                shutil.copy2(source, destination)
        save(path, value)

    with NamedTemporaryFile('w') as stream, patch.object(run, 'save', seal):
        json.dump(order, stream)
        stream.flush()
        args.workorder = Path(stream.name)
        run.prepare(args, task)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('identity', help='map o/x/r/h/b, arm 0/2, optional retry suffix r')
    parser.add_argument('--task', default='e06maps')
    parser.add_argument('--session', required=True, type=int)
    args = parser.parse_args()
    if not re.fullmatch('[oxrhb][02]r?', args.identity) or not re.fullmatch('[a-z][a-z0-9-]{1,15}', args.task):
        parser.error('Use a short task ID and a registered map/arm ID')
    prepare(args)
