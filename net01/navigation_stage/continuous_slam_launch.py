"""Opt-in A0 launch with sequential scan matching and automatic loop closing off."""

import importlib.util
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import OpaqueFunction
import yaml


REVISION = 'slam-toolbox-continuous-local-v1'
CASE_ENV = 'NAVIGATION_STAGE_CONTINUOUS_SLAM_CASE'
PREDECESSOR = Path(__file__).resolve().parents[1] / 'nav2_footprint_critic_launch.py'
PROOF = 'continuous-slam-revision.json'
ORIGINAL_LINE = '\n    do_loop_closing: true\n'
EFFECTIVE_LINE = '\n    do_loop_closing: false\n'

spec = importlib.util.spec_from_file_location('navigation_stage_footprint_predecessor', PREDECESSOR)
predecessor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(predecessor)


def apply_continuous_slam(directory):
    """Keep exact original files and change the single launch-generated scalar."""
    files = []
    changes = []
    for robot in ('tb1', 'tb2', 'tb3'):
        path = directory / f'slam_{robot}.yaml'
        original = path.read_text()
        params = yaml.safe_load(original)[f'/{robot}/slam_toolbox']['ros__parameters']
        if (params['do_loop_closing'] is not True or params['use_scan_matching'] is not True
                or original.count(ORIGINAL_LINE) != 1):
            raise ValueError(f'{robot} requires the original generated SLAM mapping configuration')
        saved = path.with_suffix('.before-continuous-slam.yaml')
        files.append((path, saved, original))
        changes.append(dict(robot=robot, node=f'/{robot}/slam_toolbox',
            original_params=str(saved), effective_params=str(path),
            original_do_loop_closing=True, effective_do_loop_closing=False, use_scan_matching=True))

    proof = directory / PROOF
    if proof.exists():
        raise FileExistsError(proof)
    for _, saved, original in files:
        with saved.open('x') as stream:
            stream.write(original)
    for path, _, original in files:
        path.write_text(original.replace(ORIGINAL_LINE, EFFECTIVE_LINE, 1))
    with proof.open('x') as stream:
        json.dump(dict(revision=REVISION, case_directory=str(directory), applied_before_actions=True,
                       predecessor_launch=str(PREDECESSOR), changes=changes), stream, indent=2)
        stream.write('\n')


def launch_setup(context):
    env = context.environment
    directory = env.get('BASE01_RUN_DIR')
    if not directory or env.get(CASE_ENV) != directory or env.get('NET01_DIRECT_REFERENCE') != '1':
        raise ValueError('Continuous SLAM requires the exact released direct A0 case')
    actions = predecessor.launch_setup(context)
    apply_continuous_slam(Path(directory))
    return actions


def generate_launch_description():
    entities = predecessor.generate_launch_description().entities
    if sum(isinstance(action, OpaqueFunction) for action in entities) != 1:
        raise RuntimeError('Expected one original footprint-critic launch callback')
    return LaunchDescription([
        OpaqueFunction(function=launch_setup) if isinstance(action, OpaqueFunction) else action
        for action in entities
    ])
