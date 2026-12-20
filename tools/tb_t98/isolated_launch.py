"""Place the existing Waffle navigation stack in three separate ROS domains."""
import json
import os
from pathlib import Path
import signal
from unittest.mock import patch

from launch import LaunchDescription
from launch.actions import (ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from navigation_stage import four_transport_slam_launch as original
from tools.tb_t98.motion import motion_period_ns
from tools.tb_t98.cadence import HQ_REVISION, STATIC_TF
from tools.tb_t98.transport import ROBOT_DOMAINS, TRANSPORT


ENDPOINT = '/mnt/tools/tb_t98/endpoint.py'
EXIT_ORDER = ('lifecycle_manager', 'bt_navigator', 'waypoint_follower', 'behavior_server',
              'controller_server', 'planner_server', 'smoother_server', 'velocity_smoother',
              'multirobot_slam_toolbox_node', 'robot_state_publisher', 'joint_state_publisher',
              'static_transform_publisher', 'relay')
RELAY_EXIT_ORDER = tuple(name for name in EXIT_ORDER if name != 'static_transform_publisher')


def orderly_shutdown(case, session, ports, *, server_last=False, exit_order=EXIT_ORDER):
    """After the gateway has closed, tear down one DDS participant per car at a time."""
    live = {}
    queues = []
    expected = {(r, program) for r in ROBOT_DOMAINS for program in exit_order} | {None}
    if server_last:
        expected.add('gzserver')

    def interrupt(action):
        return EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,
                                             process_matcher=matches_action(action)))

    def begin(event, context):
        if not event.due_to_sigint or not context.noninteractive or len(live) != len(expected):
            return
        try:
            proof = json.loads((case/'network-gateway-production-exit.json').read_text())
        except (OSError, json.JSONDecodeError):
            return  # Incomplete shutdown uses the original launch handling.
        if (proof.get('case'), proof.get('session_id'), proof.get('actual_main_return_code')) != (
                str(case), session, 0):
            return
        actions = {key: action for action, key in live.items()}
        queues.extend([[actions[r, program] for program in exit_order] for r in ROBOT_DOMAINS])
        print('Waffle shutdown: close robot domains, then ports' +
              (', then gzserver' if server_last else ''), flush=True)
        # Arm the original Humble escalation timers immediately for every child.
        # The stock OnShutdown then observes the already-set shutdown future.
        timers = [OpaqueFunction(function=a._shutdown_process, kwargs={'send_sigint': False})
                  for a in live]
        return timers + [interrupt(q[0]) for q in queues]

    def started(event, context):
        cmd = event.cmd
        if event.action is ports:
            live[ports] = None
        elif server_last and any(Path(word).name == 'gzserver' for word in cmd):
            live[event.action] = 'gzserver'
        elif cmd[2:3] == [ENDPOINT] and cmd[3] in ROBOT_DOMAINS:
            live[event.action] = (cmd[3], 'relay' if '--robot' in cmd else Path(cmd[4]).name)
        else:
            return
        # Register last (highest priority) only when all delayed nodes exist.
        if len(live) == len(expected) and set(live.values()) == expected:
            context.register_event_handler(OnShutdown(on_shutdown=begin))

    def exited(event, context):
        live.pop(event.action, None)
        if server_last and queues and event.action is ports:
            # No port, SLAM or navigation process can still issue a call into
            # the simulator. The original escalation timers remain armed.
            servers = [a for a, key in live.items() if key == 'gzserver']
            if not servers:
                return
            # The physics gate has sealed and every client port exited. Let
            # Gazebo handle the stop in its own main loop, outside SIGINT.
            try:
                fd = os.open(f'/tmp/waffle-stop-{session}.fifo',
                             os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
                with os.fdopen(fd, 'wb', buffering=0) as pipe:
                    pipe.write(b'S')
                print('Waffle ports closed, requested native server stop', flush=True)
                return
            except OSError as error:
                print(f'Waffle native shutdown unavailable: {error}', flush=True)
                return [interrupt(a) for a in servers]
        for q in queues:
            if q and event.action is q[0]:
                while q and q[0] not in live:
                    q.pop(0)
                if q:
                    return [interrupt(q[0])]
                if not any(queues) and ports in live:
                    return [interrupt(ports)]

    return [RegisterEventHandler(OnProcessStart(on_start=started)),
            RegisterEventHandler(OnProcessExit(on_exit=exited))]


def robot_group(case, robot, action):
    """Scope the environment and prefix through Nav2's nested launch includes."""
    config = case.parent/'prepared'/f'{case.name}.{robot}.json'
    prefix = f'/usr/bin/python3 -B {ENDPOINT} {robot}'
    return GroupAction(actions=[
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(ROBOT_DOMAINS[robot])),
        SetEnvironmentVariable('EXP02_READY', str(config)), action],
        launch_configurations={'launch-prefix': prefix})


def launch_setup(context):
    env = context.environment
    case = Path(env['BASE01_RUN_DIR'])
    config = json.loads(Path(env['EXP02_READY']).read_text())
    motion_period_ns(config['tb_t98'])
    if (env['NET01_DIRECT_REFERENCE'] != '0' or env['NET01_MODE'] != 'A'
            or env['NET01_ROS_DELAY_WALL_MS'] != '0'
            or env['NET01_SESSION_ID'] != str(config['network']['session_id'])
            or config['tb_t98']['transport'] != TRANSPORT
            or config['tb_t98']['robot_domains'] != ROBOT_DOMAINS):
        raise ValueError('Expected a sealed isolated Waffle launch')

    # Wrap the original constructors before OnProcessExit saves the delayed
    # tb2/tb3 actions. The spawn handles remain the original R92 Node objects.
    inline_tf = config['tb_t98'].get('static_tf') == STATIC_TF
    placed = set()

    def relay(robot):
        command = ['/usr/bin/python3', '-B', '/mnt/tools/tb_t98/relay.py', '--robot', robot,
                   '--ros-args', '-p', 'use_sim_time:=true']
        if inline_tf:
            command.extend(['-r','/tf_static:=tf_static'])
        return robot_group(case, robot, ExecuteProcess(cmd=command,output='screen'))

    def robot_node(**kwargs):
        if inline_tf and kwargs['package']=='tf2_ros' and kwargs['executable']=='static_transform_publisher':
            robot = kwargs['namespace'][0].lstrip('/')
            pose, = (r for r in config['robots'] if r['name']==robot)
            expected = ['--x',str(pose['x']),'--y',str(pose['y']),'--yaw',str(pose['yaw']),
                        '--frame-id','merge_map','--child-frame-id','map']
            if kwargs['arguments'] != expected or robot in placed:
                raise ValueError(f'{robot}: unexpected or duplicate static map calibration')
            placed.add(robot)
            return relay(robot)
        action = Node(**kwargs)
        if kwargs['package'] == 'gazebo_ros':
            return action
        return robot_group(case, kwargs['namespace'][0].lstrip('/'), action)

    def include(*args, **kwargs):
        action = IncludeLaunchDescription(*args, **kwargs)
        namespace = dict(action.launch_arguments).get('namespace')
        return robot_group(case, namespace[0].lstrip('/'), action) if namespace else action

    base = original.predecessor
    while hasattr(base, 'base'):
        base = base.base
    with patch.multiple(base._frozen, Node=robot_node, IncludeLaunchDescription=include):
        actions = original.launch_setup(context)
    if inline_tf and placed != set(ROBOT_DOMAINS):
        raise ValueError('Missing per-robot map calibration')

    if config['tb_t98'].get('hq_revision') == HQ_REVISION:
        from tools.tb_t98.native_contacts import install
        install(case, config)

    # Replace the old all-robot relay. The simulation-facing ports stay on R92.
    index, = (i for i, action in enumerate(actions) if type(action) is ExecuteProcess
              and [perform_substitutions(context, part) for part in action.cmd[:4]] ==
              ['python3', '-B', '/mnt/net01/shared_navigation_map.py', '--relay'])
    ports = ExecuteProcess(cmd=['/usr/bin/python3', '-B', '/mnt/tools/tb_t98/ports.py'], output='screen')
    relays = [] if inline_tf else [relay(robot) for robot in ROBOT_DOMAINS]
    actions[index:index+1] = [ports, *relays]
    return orderly_shutdown(case, config['network']['session_id'], ports,
                            server_last=config['tb_t98'].get('hq_revision') == HQ_REVISION,
                            exit_order=RELAY_EXIT_ORDER if inline_tf else EXIT_ORDER) + actions


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup) if isinstance(action, OpaqueFunction) else action
        for action in original.generate_launch_description().entities])
