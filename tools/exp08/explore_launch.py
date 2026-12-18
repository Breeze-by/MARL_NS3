"""EXP-08 direct ROS launch. Both native Nav2 Twist writers pass the local fence."""
import json
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import SetRemap

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from navigation_stage import continuous_slam_launch as base
from tools.exp03.resource_leasing import ROBOTS
from tools.exp08.explore_config import ROOT, VERSION, case_config, private_topic


def relay_exited(event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason=f'EXP-08 motion relay exited ({event.returncode})'))]


def launch_setup(context):
    directory, session, variant = case_config(context.environment)
    actions = base.launch_setup(context)
    remaps = [(f'{node}:/{robot}/{topic}', private_topic(robot, source))
              for robot in ROBOTS for node, topic, source in (
                  ('velocity_smoother', 'cmd_vel_smoothed', 'smoother'),
                  ('behavior_server', 'cmd_vel', 'behavior'))]
    relay = ExecuteProcess(cmd=['/usr/bin/python3', '-B', '-m', 'tools.exp08.relay'],
                           cwd=str(ROOT), output='screen')
    with (directory/'exp08-launch.json').open('x') as f:
        json.dump(dict(revision=VERSION, session_id=session, coordination_variant=variant,
                       remaps=remaps, a0_drive_topics=[f'/{robot}/cmd_vel' for robot in ROBOTS]),
                  f, indent=2)
    return [*[SetRemap(src=a, dst=b) for a,b in remaps],
            RegisterEventHandler(OnProcessExit(target_action=relay, on_exit=relay_exited)),
            relay, *actions]


def generate_launch_description():
    entities = base.generate_launch_description().entities
    if sum(isinstance(action, OpaqueFunction) for action in entities) != 1:
        raise RuntimeError('Expected the continuous SLAM launch callback')
    return LaunchDescription([OpaqueFunction(function=launch_setup) if isinstance(action, OpaqueFunction)
                              else action for action in entities])
