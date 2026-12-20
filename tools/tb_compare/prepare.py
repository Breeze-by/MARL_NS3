"""Prepare a Waffle work order using the original EXP-02 launcher and EXP-06 fixtures."""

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

read = run.post_case.read


def condition(identity):
    if not re.fullmatch('[zwpr][1-3]f[01]a[0-3]r?', identity):
        raise ValueError(f'Unknown Waffle comparison arm: {identity}')
    return dict(reference=identity[0], frontier_variant=identity[2:4].upper(),
                assignment_variant=identity[4:6].upper(), coordination_variant='C0')


def slot_for(task, identity):
    """A startup successor changes the physical ID and session only."""
    base = identity.rstrip('r')
    slot, = [s for s in read(task / 'plan.json')['slots'] if s['identity'] == base]
    if base != identity:
        successor = read(task / f'{identity}.retry.json')
        if successor != dict(slot, identity=identity, session=slot['session'] + 100):
            raise ValueError(f'{identity}: successor differs from its registered condition')
        return successor
    return slot


def sources(config):
    tools = CODE.parent
    common = REPO / 'workspace/src/multi_robot_exploration/multi_robot_exploration'
    paths = [CODE / 'prepare.py', CODE / 'hq.py', CODE / 'audit.py',
             tools / 'exp05/maps_hq.py', tools / 'exp05/maps_audit.py', tools / 'exp05/audit.py',
             tools / 'exp06/fixtures.py', tools / 'exp05/assignment.py',
             REPO / 'net01/room_coordination/plain_selector.py',
             REPO / 'net01/room_coordination/route_admission.py',
             REPO / 'net01/active_route_guard.py', REPO / 'workspace/gz01/headquarters.py',
             common / 'allocation.py', common / 'joint.py']
    if config['frontier_variant'] == 'F1':
        paths.extend((tools / 'exp04/adapter.py', tools / 'exp04/frontiers.py'))
    if config['assignment_variant'] != 'A0':
        paths.append(tools / 'exp05/rooms_hq.py')
    return paths


def prepare(task, slot):
    name = slot['identity']
    config = condition(name)
    if slot_for(task, name) != slot or any(slot[k] != v for k, v in config.items()):
        raise ValueError(f'{name}: schedule and requested arm disagree')
    fixture = task / 'fixtures' / config['reference']
    scene_path, qualification = fixture / 'scene.json', fixture / 'qualification.json'
    scene, checked = read(scene_path), read(qualification)
    starts = [[r[k] for k in ('x', 'y', 'yaw')] for r in scene['robots']]
    if (not checked['qualified'] or checked['scene_relative_phase'] != run.relative(scene_path)
            or checked['starts'] != starts or checked['physics_seed'] != scene['physics_seed']
            or checked['world_relative_phase'] != scene['world_relative_phase']
            or checked['reference_cells'] != round(scene['reference_area_m2'] / .0025)):
        raise ValueError(f'{name}: scene differs from EXP-06 qualification')

    config.update(map=scene['id'], scene_id=scene['id'])
    scope = 'TurtleBot3 Waffle ROS-direct exploration, original C0 and navigation safety'
    order = dict(scenario_id=f'TB-{name}', mode='exploration', goals=[], resources=[],
                 exp05_maps=config, scope=scope)
    args = argparse.Namespace(task=task.name, identity=name, session=slot['session'], scene=scene_path,
                              physics_seed=slot['physics_seed'], native_seed=slot['network_seed'],
                              native_contacts=True, native_contact_backend=slot.get('native_contact_backend'))
    paths = sources(config)
    inputs = [scene_path, qualification, task / 'plan.json']
    if name.endswith('r'):
        inputs.append(task / f'{name}.retry.json')
    bindings = run.file_bindings(paths + inputs)
    save = run.save

    def seal(path, value):
        if path == task / 'prepared' / f'{name}.json':
            ready = value['ready']
            if ready['world_sha256'] != scene['world_sha256']:
                raise ValueError(f'{name}: qualified world changed before sealing')
            ready.update(exp05_maps=config, purpose=scope)
            ready['formal_checkpoint']['scope'] = scope
            ready['exp02']['phase'] = 'tb_compare'
            ready['exp02']['source_bindings'].update(bindings)
            coord = ready['coordination_variant']
            coord['hq_bootstrap'] = run.relative(CODE / 'hq.py')
            coord['source_sha256'].update(bindings)
            if config['assignment_variant'] != 'A0':
                coord.update(plain_marker='exp05_selector_applied', plain_revision='exp05-f0-c0-v1')
            for source in paths:
                dest = task / f'{name}-src' / source.relative_to(REPO)
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, dest)
        save(path, value)

    with NamedTemporaryFile('w') as stream, patch.object(run, 'save', seal):
        json.dump(order, stream)
        stream.flush()
        args.workorder = Path(stream.name)
        run.prepare(args, task)
