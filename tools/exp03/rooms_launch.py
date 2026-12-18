"""Route every Nav2 motion producer through the scoped Rooms command relay."""

import json
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import SetRemap

from navigation_stage import continuous_slam_launch as base


sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.exp03.rooms_config import REPO, VERSION, case_config


ROBOTS = ('tb1', 'tb2', 'tb3')
RELAY = Path(__file__).with_name('exploration_relay.py')


def motion_remaps():
    from tools.exp03.exploration_relay import private_topic

    return [(f'{node}:/{robot}/{topic}', private_topic(robot, source))
            for robot in ROBOTS for node, topic, source in (
                ('velocity_smoother', 'cmd_vel_smoothed', 'smoother'),
                ('behavior_server', 'cmd_vel', 'behavior'))]


def relay_exited(event, context):
    if not context.is_shutdown:
        return [EmitEvent(event=Shutdown(reason=f'Rooms motion relay exited ({event.returncode})'))]
    return []


def launch_setup(context):
    env = context.environment
    directory, session, config = case_config(env)
    if env.get('BASE01_RUN_DIR') != str(directory):
        raise ValueError('Rooms launch directory differs from the released case')
    actions = base.launch_setup(context)
    remaps = motion_remaps()
    relay = ExecuteProcess(cmd=['/usr/bin/python3', '-B', '-m', 'tools.exp03.exploration_relay'],
                           cwd=str(REPO), output='screen')
    with (directory / 'rooms-launch.json').open('x') as stream:
        json.dump(dict(version=VERSION, session_id=session, mode=config['mode'], source=str(RELAY),
                       remaps=remaps, a0_drive_topics=[f'/{robot}/cmd_vel' for robot in ROBOTS]),
                  stream, indent=2)
        stream.write('\n')
    return [*[SetRemap(src=src, dst=dst) for src, dst in remaps],
            RegisterEventHandler(OnProcessExit(target_action=relay, on_exit=relay_exited)), relay, *actions]


def generate_launch_description():
    original = base.generate_launch_description().entities
    if sum(isinstance(action, OpaqueFunction) for action in original) != 1:
        raise RuntimeError('Expected one original Rooms launch callback')
    return LaunchDescription([OpaqueFunction(function=launch_setup) if isinstance(action, OpaqueFunction)
                              else action for action in original])
