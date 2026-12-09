"""Run the frozen stage-v2 continuous SLAM configuration over four transports."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from navigation_stage.continuous_slam_launch import CASE_ENV, apply_continuous_slam, predecessor
from navigation_stage.four_transport_contract import validate_environment


def launch_setup(context):
    env = context.environment
    directory = env.get('BASE01_RUN_DIR')
    if not directory or env.get(CASE_ENV) != directory:
        raise ValueError('Continuous SLAM requires the exact stage-v2 case directory')
    validate_environment(env, headquarters=False)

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
