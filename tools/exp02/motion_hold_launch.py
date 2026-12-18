"""Opt-in launch overlay for the paired EXP-02 simulation motion relay.

Only the nominated namespaces receive rule pairs. These are node-specific ROS
rules with absolute match names. The original A0 observer and gateway still
write zero directly to the drive topic, including on relay or action failure.
"""

import importlib.util
import json
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import SetRemap

from navigation_stage import continuous_slam_launch as base


RELAY_SOURCE = Path(__file__).with_name('motion_hold.py')
spec = importlib.util.spec_from_file_location('exp02_motion_hold_runtime', RELAY_SOURCE)
relay = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = relay
spec.loader.exec_module(relay)


def motion_remaps(robots):
    return [(f'{node}:/{robot}/{source}', relay.private_topic(robot))
            for robot in robots for node, source in (
                ('velocity_smoother', 'cmd_vel_smoothed'), ('behavior_server', 'cmd_vel'))]


def relay_exited(event, context):
    if context.is_shutdown:
        return []
    # If the relay vanishes before it can issue an A0 fault, fail the owned
    # launch. A0's supervisor still owns cancellation and direct stop traffic.
    return [EmitEvent(event=Shutdown(reason=f'EXP-02 motion relay exited early ({event.returncode})'))]


def launch_setup(context):
    directory, session, robots, holds = relay.load_case(context.environment)
    remaps = motion_remaps(robots)
    actions = base.launch_setup(context)
    process = ExecuteProcess(cmd=['/usr/bin/python3', '-B', str(RELAY_SOURCE)], output='screen')
    with (directory / 'motion-hold-launch.json').open('x') as stream:
        json.dump(dict(version=relay.VERSION, session_id=session, robots=robots,
                       holds=list(holds), remaps=remaps, relay_source=str(RELAY_SOURCE),
                       unchanged_drive_topics=[f'/{robot}/cmd_vel' for robot in robots],
                       base_launch=str(Path(base.__file__))), stream, indent=2)
        stream.write('\n')
    return [*[SetRemap(src=src, dst=dst) for src, dst in remaps],
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=relay_exited)),
            process, *actions]


def generate_launch_description():
    original = list(base.generate_launch_description().entities)
    if sum(isinstance(action, OpaqueFunction) for action in original) != 1:
        raise RuntimeError('The admitted EXP-02 stage launch seam changed')
    return LaunchDescription([OpaqueFunction(function=launch_setup) if isinstance(action, OpaqueFunction)
                              else action for action in original])
