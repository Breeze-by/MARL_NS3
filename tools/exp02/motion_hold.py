#!/usr/bin/env python3
"""Simulation-only EXP-02 command relay for a scheduled, owned-UUID hold.

The paired control declares the same robots with an empty holds list. A hold
is triggered only by the registered G-clock window and original A0 ownership.
The resource label is for evaluation. This process never reads robot pose,
publishes a navigation goal, calls a lifecycle service or changes the clock.
"""

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import time


VERSION = 'exp02-motion-hold-v1'
NS = 1_000_000_000
ZERO = (0.,) * 6
ROBOTS = ('tb1', 'tb2', 'tb3')
ARM_SLACK_NS = 100_000_000
FRESH_WALL_NS = 500_000_000
NODE = 'exp02_motion_hold'
JOURNAL = 'controller/allocation-events.jsonl'
EVENTS = 'motion-hold.jsonl'
UNKNOWN_ENDPOINT_FIELDS = {'_NODE_NAMESPACE_UNKNOWN_', '_NODE_NAME_UNKNOWN_'}


@dataclass(frozen=True)
class Hold:
    id: str
    robot: str
    goal_id: str
    resource: str
    start_ns: int
    release_ns: int


def sim_ns(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Expected finite Gazebo seconds')
    return round(value * NS)


def load_profile(order):
    profile = order['motion_holds']
    robots = tuple(profile['robots'])
    if profile['version'] != VERSION or not robots or len(set(robots)) != len(robots) or not set(robots) <= set(ROBOTS):
        raise ValueError('Invalid EXP-02 motion_holds version or robot set')
    goals = {(row['robot'], row.get('goal_id', str(index))): sim_ns(row['release_g'])
             for index, row in enumerate(order['goals'], 1)}
    resources = {row['id'] for row in order['resources']}
    start, end = sim_ns(order['start_g']), sim_ns(order['end_g'])
    holds = {}
    ids = set()
    for row in profile['holds']:
        hold = Hold(row['id'], row['robot'], row['goal_id'], row['resource'],
                    sim_ns(row['start_g']), sim_ns(row['release_g']))
        armed_after = goals.get((hold.robot, hold.goal_id))
        if (not isinstance(hold.id, str) or not hold.id or hold.id in ids
                or hold.robot not in robots or hold.robot in holds or hold.resource not in resources
                or armed_after is None or not max(start, armed_after) < hold.start_ns < hold.release_ns < end
                or hold.release_ns - hold.start_ns >= 10 * NS):
            raise ValueError(f'Invalid or duplicate scoped motion hold {hold!r}')
        holds[hold.robot] = hold
        ids.add(hold.id)
    return robots, holds


def load_case(env):
    repo = Path(__file__).resolve().parents[2]
    ready_path = Path(env['EXP02_READY']).resolve()
    ready_path.relative_to(repo / 'local-runs')
    ready = json.loads(ready_path.read_text())
    directory = repo / ready['case_relative_phase']
    directory = directory.resolve()
    directory.relative_to(repo / 'local-runs')
    network = ready['network']
    session = network['session_id']
    launcher = Path(__file__).with_name('motion_hold_launch.py').resolve().relative_to(repo).as_posix()
    if (network['mode'] != 'A' or network['direct_reference'] is not True
            or env.get('ROS_DOMAIN_ID') != '92' or env.get('NET01_DIRECT_REFERENCE') != '1'
            or env.get('NET01_TIME_CONTROL') != '1' or env.get('NET01_SESSION_ID') != str(session)
            or env.get('BASE01_RUN_DIR') != str(directory)
            or env.get('NAVIGATION_STAGE_CONTINUOUS_SLAM_CASE') != str(directory)
            or ready['coordination_variant']['localization_launcher'] != launcher
            or not all(ready.get(key) is True for key in ('execution_authorized',
                'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise ValueError('Motion hold requires the exact admitted ROS-direct simulation case')
    workorder = (repo / ready['exp02']['workorder']).resolve()
    workorder.relative_to(repo / 'local-runs')
    order = json.loads(workorder.read_text())
    if order['motion_holds'] != ready['exp02']['motion_hold_profile']:
        raise ValueError('Motion hold differs from the sealed workorder')
    robots, holds = load_profile(order)
    return directory, session, robots, holds


def private_topic(robot):
    return f'/{robot}/exp02_motion_input'


def velocity_graph(robot, ingress, egress, drive_seen):
    expected = {f'/{robot}/velocity_smoother', f'/{robot}/behavior_server'}
    allowable = {f'/{NODE}', '/base01_observer', '/net01_gateway_r'}
    unresolved = {name for name in ingress | egress
                  if UNKNOWN_ENDPOINT_FIELDS.intersection(name.split('/'))}
    unexpected = ((ingress - expected) | (egress - allowable)) - unresolved
    return dict(private_writers=sorted(ingress), drive_writers=sorted(egress), drive_seen=drive_seen,
                unresolved_writers=sorted(unresolved), unexpected_writers=sorted(unexpected),
                ready=ingress == expected and egress == allowable and drive_seen)


@dataclass
class Ownership:
    hold: Hold
    token: int | None = None
    uuid: str | None = None
    accepted: bool = False
    status: dict = field(default_factory=dict)

    def observe(self, row, session):
        kind = row['kind']
        if kind == 'exp02_fixed_goal_attempt' and row['goal_id'] == self.hold.goal_id:
            if row['allocator_rejection'] is None:
                self.token = row['token']
        elif self.token is not None and row.get('token') == self.token:
            if kind == 'a0_safety_ack' and row['original_kind'] == 'rl_actual_nav2_goal_request':
                ack = row['safety_ack']
                if (ack['ok'] and ack['registered'] and not row['not_dispatched']
                        and ack['session_id'] == session and ack['uuid'] == row['request_uuid']):
                    self.uuid = ack['uuid']
            elif self.uuid and row.get('request_uuid') == self.uuid:
                if kind == 'rl_actual_nav2_goal_response':
                    self.accepted = row['accepted'] and row['accepted_uuid'] == self.uuid
                elif kind == 'rl_actual_nav2_goal_result':
                    self.accepted = False

    def executing(self):
        return (self.accepted and self.status.get(self.uuid) == 2
                and not any(uuid != self.uuid and state in (1, 2, 3) for uuid, state in self.status.items()))


@dataclass
class Gate:
    ownership: Ownership
    state: str = 'scheduled'

    def advance(self, now, permitted, *, graph_ready=True, graph_pending=False):
        """One transition, or None. Safety loss during hold never resumes it."""
        hold = self.ownership.hold
        if self.state == 'scheduled' and now >= hold.start_ns:
            if now >= hold.release_ns or now - hold.start_ns > ARM_SLACK_NS:
                self.state = 'missed'
                return 'hold_missed', 'clock_trigger_missed'
            if not permitted or not self.ownership.executing():
                self.state = 'missed'
                return 'hold_missed', 'missing_execution_or_safety_permission'
            if graph_pending:
                return None  # The fixed start stays in force, within ARM_SLACK_NS.
            if not graph_ready:
                self.state = 'missed'
                return 'hold_missed', 'velocity_graph_not_ready'
            self.state = 'holding'
            return 'hold_started', None
        if self.state == 'holding':
            if not permitted or not self.ownership.executing():
                self.state = 'aborted'
                return 'hold_aborted', 'execution_or_safety_permission_lost'
            if not graph_ready:
                if graph_pending and now < hold.release_ns:
                    return None  # Hold zero while discovery resolves, before the fixed release.
                self.state = 'aborted'
                return 'hold_aborted', 'velocity_graph_not_ready'
            if now >= hold.release_ns:
                self.state = 'released'
                return 'hold_released', None
        return None


def main():
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_action_status_default, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock as ClockMessage
    from std_msgs.msg import String

    directory, session, robots, holds = load_case(os.environ)

    class Relay(Node):
        def __init__(self):
            super().__init__(NODE, enable_rosout=False, start_parameter_services=False)
            self.events = (directory / EVENTS).open('x', buffering=1)
            self.now = None
            self.clock_received = None
            self.gateway = self.control = None
            self.faulted = False
            self.journal = None
            self.gates = {robot: Gate(Ownership(hold)) for robot, hold in holds.items()}
            self.graph = {}
            self.outputs = {robot: self.create_publisher(Twist, f'/{robot}/cmd_vel', 1) for robot in robots}
            self.fault_output = self.create_publisher(String, '/net01/guard_fault', 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(ClockMessage, '/clock', self.clock, qos_profile_sensor_data)
            self.create_subscription(String, '/net01/gateway_state', self.on_gateway, latched)
            self.create_subscription(String, '/net01/time_control_state', self.on_control, latched)
            self.create_subscription(String, '/net01/guard_fault', self.on_fault, 10)
            for robot in robots:
                self.create_subscription(Twist, private_topic(robot), lambda m, r=robot: self.command(r, m), 1)
                if robot in self.gates:
                    self.create_subscription(GoalStatusArray, f'/{robot}/navigate_to_pose/_action/status',
                                             lambda m, r=robot: self.status(r, m), qos_profile_action_status_default)
            self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.record('relay_started', robots=robots, pid=os.getpid(), version=VERSION)

        def record(self, event, **fields):
            self.events.write(json.dumps(dict(kind='exp02_motion_' + event, session_id=session,
                                               sim_ns=self.now, monotonic_ns=time.monotonic_ns(), **fields)) + '\n')

        def clock(self, message):
            now = message.clock.sec * NS + message.clock.nanosec
            if self.now is not None and now < self.now:
                self.fail('clock_rollback')
                return
            self.now = now
            self.clock_received = time.monotonic_ns()
            for robot in self.gates:
                self.transition(robot)

        def on_gateway(self, message):
            data = json.loads(message.data)
            if data['session_id'] == session and data.get('direct_reference') is True:
                self.gateway = data, time.monotonic_ns()

        def on_control(self, message):
            data = json.loads(message.data)
            if data['session_id'] == session:
                self.control = data, time.monotonic_ns()

        def on_fault(self, message):
            if json.loads(message.data).get('session_id') == session:
                self.faulted = True
                for robot in robots:
                    self.publish_zero(robot)

        def status(self, robot, message):
            self.gates[robot].ownership.status = {
                bytes(item.goal_info.goal_id.uuid).hex(): item.status for item in message.status_list}

        def a0_permitted(self, robot):
            wall = time.monotonic_ns()
            if (self.faulted or self.now is None
                    or wall - self.clock_received > FRESH_WALL_NS or self.control is None or self.gateway is None):
                return False
            (control, ctl_wall), (gateway, gw_wall) = self.control, self.gateway
            guard = gateway['guards'][robot[2:]]
            return (wall - min(ctl_wall, gw_wall) <= FRESH_WALL_NS and control['mode'] == 'RUN'
                    and not any(control[key] for key in ('failure', 'authority_exited', 'expected_shutdown'))
                    and gateway['connected'] and not gateway['failure'] and guard['armed']
                    and guard['fault'] is None and guard['reason'] is None)

        def permitted(self, robot):
            return self.graph.get(robot, {}).get('ready', False) and self.a0_permitted(robot)

        def hold_fields(self, robot):
            gate = self.gates.get(robot)
            if gate is None:
                return dict(robot=robot, hold_id=None, uuid=None, state='control')
            hold = gate.ownership.hold
            return dict(robot=robot, hold_id=hold.id, resource=hold.resource, goal_id=hold.goal_id,
                        token=gate.ownership.token, uuid=gate.ownership.uuid, state=gate.state,
                        start_ns=hold.start_ns, release_ns=hold.release_ns)

        def transition(self, robot):
            gate = self.gates[robot]
            hold = gate.ownership.hold
            if ((gate.state == 'scheduled' and self.now >= hold.start_ns)
                    or (gate.state == 'holding' and self.now >= hold.release_ns)):
                self.check_graph(robot)
            graph = self.graph.get(robot, {})
            event = gate.advance(self.now, self.a0_permitted(robot), graph_ready=graph.get('ready', False),
                                 graph_pending=bool(graph.get('unresolved_writers')))
            if event is None:
                return
            kind, reason = event
            self.record(kind, reason=reason, **self.hold_fields(robot))
            if kind in ('hold_started', 'hold_aborted'):
                self.publish_zero(robot)
            if kind == 'hold_aborted':
                self.fail('held_uuid_or_safety_lost', robot)

        def publish_zero(self, robot):
            self.outputs[robot].publish(Twist())

        def command(self, robot, message):
            requested = tuple(getattr(vector, axis) for vector in (message.linear, message.angular)
                              for axis in ('x', 'y', 'z'))
            gate = self.gates.get(robot)
            state = None if gate is None else gate.state
            if not all(map(math.isfinite, requested)):
                self.fail('nonfinite_private_twist', robot)
                return
            permit = self.permitted(robot)
            if permit and any(requested) and state not in ('holding', 'aborted'):
                self.check_graph(robot)
                permit = self.permitted(robot)
            apply = permit and state not in ('holding', 'aborted')
            self.outputs[robot].publish(message if apply else Twist())
            self.record('command', requested=requested, applied=requested if apply else ZERO,
                        safety_permitted=permit, **self.hold_fields(robot))

        def fail(self, reason, robot=None):
            if not self.faulted:
                self.faulted = True
                self.record('relay_fault', reason=reason, robot=robot)
                self.fault_output.publish(String(data=json.dumps(dict(
                    session_id=session, robot=robot, reason='exp02_motion:' + reason))))
            for name in robots:
                self.publish_zero(name)

        def check_graph(self, robot):
            def names(endpoints):
                return {f'{e.node_namespace.rstrip("/")}/{e.node_name}' for e in endpoints}

            drive_topic = f'/{robot}/cmd_vel'
            ingress = names(self.get_publishers_info_by_topic(private_topic(robot)))
            egress = names(self.get_publishers_info_by_topic(drive_topic))
            drive_seen = f'/{robot}/turtlebot3_diff_drive' in names(self.get_subscriptions_info_by_topic(drive_topic))
            snapshot = velocity_graph(robot, ingress, egress, drive_seen)
            if snapshot != self.graph.get(robot):
                self.graph[robot] = snapshot
                self.record('graph', robot=robot, **snapshot)
            if snapshot['unexpected_writers']:
                self.fail('unexpected_velocity_publisher', robot)

        def tick(self):
            if self.gates:
                path = directory / JOURNAL
                if self.journal is None and path.exists():
                    self.journal = path.open('rb')
                if self.journal is not None:
                    self.read_journal()
            for robot in robots:
                self.check_graph(robot)
                if not self.permitted(robot):
                    self.publish_zero(robot)

        def read_journal(self):
            while True:
                offset = self.journal.tell()
                line = self.journal.readline()
                if not line.endswith(b'\n'):
                    self.journal.seek(offset)
                    return
                if not any(key in line for key in (b'exp02_fixed_goal_attempt', b'a0_safety_ack',
                    b'rl_actual_nav2_goal_response', b'rl_actual_nav2_goal_result')):
                    continue
                row = json.loads(line)
                if row.get('robot') in self.gates:
                    self.gates[row['robot']].ownership.observe(row, session)

    rclpy.init(args=[])
    relay = Relay()
    try:
        rclpy.spin(relay)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for robot in robots:
                relay.publish_zero(robot)
        relay.record('relay_end', holds=[relay.hold_fields(robot) for robot in robots])
        relay.events.close()
        if relay.journal is not None:
            relay.journal.close()
        relay.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
