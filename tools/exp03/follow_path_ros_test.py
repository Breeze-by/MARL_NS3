"""Opt-in Humble integration test. Run with net01/ros-python.sh -m tools.exp03.follow_path_ros_test."""

from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
from uuid import uuid4

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.graph import get_action_names_and_types
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from unique_identifier_msgs.msg import UUID

from tools.exp03 import follow_path_supervisor as supervision
from tools.exp03.follow_path_guard import FollowPathLocalStop, FollowPathRegistry, FollowPathSafetyClient


DOMAIN = 119
TIMEOUT = 5.0


def until(executor, condition, label):
    deadline = time.monotonic() + TIMEOUT
    while not condition():
        if time.monotonic() >= deadline:
            raise TimeoutError(label)
        executor.spin_once(timeout_sec=0.01)


def result(executor, future, label):
    until(executor, future.done, label)
    return future.result()


def uuid_msg(value):
    return UUID(uuid=list(bytes.fromhex(value)))


def path_goal(controller):
    goal = FollowPath.Goal(controller_id=controller, goal_checker_id='stub_checker')
    goal.path.header.frame_id = 'test_map'
    for x in (0.0, 1.0):
        pose = PoseStamped(header=goal.path.header)
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        goal.path.poses.append(pose)
    return goal


class Stub:
    def __init__(self, node, robot):
        self.delay_entered, self.release_acceptance = Event(), Event()
        self.canceled, self.pauses = [], []
        self.server = ActionServer(node, FollowPath, f'/{robot}/follow_path', self.execute,
                                   callback_group=ReentrantCallbackGroup(),
                                   goal_callback=self.goal, cancel_callback=self.cancel)
        self.pause_service = node.create_service(
            ManageLifecycleNodes, f'/{robot}/pause_stub', self.pause)

    def goal(self, goal):
        if (goal.path.header.frame_id != 'test_map' or goal.goal_checker_id != 'stub_checker'
                or [p.pose.position.x for p in goal.path.poses] != [0.0, 1.0]):
            return GoalResponse.REJECT
        if goal.controller_id == 'delayed' and not self.release_acceptance.is_set():
            self.delay_entered.set()
            if not self.release_acceptance.wait(TIMEOUT):
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel(self, goal):
        self.canceled.append(bytes(goal.goal_id.uuid).hex())
        return CancelResponse.ACCEPT

    def execute(self, goal):
        goal.publish_feedback(FollowPath.Feedback(distance_to_goal=1.0, speed=0.0))
        deadline = time.monotonic() + 2 * TIMEOUT
        while not goal.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.005)
        if goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
        return FollowPath.Result()

    def pause(self, request, response):
        self.pauses.append(request.command)
        response.success = request.command == request.PAUSE
        return response


class Observer(Node):
    def __init__(self, context, robot):
        super().__init__('observer', namespace=f'/{robot}', context=context)
        self.subscriptions_kept = []
        self.events = []
        self.counts = Counter()

    def seen(self, label):
        self.counts[label] += 1

    def event(self, kind, **fields):
        self.events.append(dict(kind=kind, **fields))

    def stop_zeros(self):
        pass


class GuardNode(Node):
    def __init__(self, context, robot):
        remaps = {
            '/tb1/follow_path/_action/' + suffix: supervision.endpoint(robot, suffix)
            for suffix in ('status', 'cancel_goal', 'get_result')
        }
        for suffix in ('status', 'cancel_goal', 'get_result'):
            remaps['/tb1/navigate_to_pose/_action/' + suffix] = f'/{robot}/other_action/{suffix}'
        remaps['/tb1/lifecycle_manager_navigation/manage_nodes'] = f'/{robot}/pause_stub'
        remaps['/net01/guard_fault'] = f'/{robot}/fault_stub'
        args = [arg for old, new in remaps.items() for arg in ('-r', f'{old}:={new}')]
        super().__init__('guard', namespace=f'/{robot}', context=context, cli_args=['--ros-args', *args])
        self.zero_writes = []

    def create_publisher(self, msg_type, *args, **kwargs):
        if msg_type is Twist:
            # Exercise the local stop without creating any velocity publisher.
            return self
        return super().create_publisher(msg_type, *args, **kwargs)

    def publish(self, message):
        self.zero_writes.append(message)


def supervisor_test(executor, observer, client, robot):
    supervisor = supervision.FollowPathSupervisor(observer, (robot,))
    # Explicit-domain executor. No rclpy default context is initialized here.
    supervisor.spin_once = lambda node, timeout_sec: executor.spin_once(timeout_sec=timeout_sec)
    endpoint = f'/{robot}/follow_path'
    until(executor, lambda: client.server_is_ready() and
          (endpoint, ['nav2_msgs/action/FollowPath']) in get_action_names_and_types(observer),
          'typed FollowPath graph discovery')
    uuid = uuid4().hex
    key = (robot, uuid)
    goal = result(executor, client.send_goal_async(path_goal('plain'), goal_uuid=uuid_msg(uuid)), 'SendGoal')
    assert goal.accepted and bytes(goal.goal_id.uuid).hex() == uuid
    until(executor, lambda: any(
        row['kind'] == 'follow_path_action_feedback' and row['goal'] == uuid and row['remaining'] == 1.0
        for row in observer.events) and GoalStatus.STATUS_EXECUTING in supervisor.status_states[key],
        'typed feedback and executing status')
    terminal = goal.get_result_async()
    identity = dict(robot=robot, request_uuid=uuid, token=1)
    supervisor.cancel([dict(identity, kind=supervision.REQUEST),
                       dict(identity, kind=supervision.RESPONSE, accepted=True, accepted_uuid=uuid)], [])
    response = result(executor, terminal, 'typed client GetResult')
    assert isinstance(response.result, FollowPath.Result) and response.status == GoalStatus.STATUS_CANCELED
    until(executor, lambda: supervisor.closure(True)['closed'], 'independent supervisor closure')
    closure = supervisor.closure(True)
    assert closure['cancel_all'][robot]['goal_ids'] == [uuid], closure
    until(executor, lambda: (GoalStatus.STATUS_CANCELED, 'status') in supervisor.terminals[key],
          'independent terminal status')
    return dict(endpoint=endpoint, uuid=uuid, cancel_code=closure['cancel_all'][robot]['return_code'],
                terminal_status=response.status, closure=closure['closed'])


def guard_test(executor, node, client, stub, robot):
    session = 8301
    local = FollowPathLocalStop(node, 1, session)
    # Only permission-source inputs are injected. Real registry and stop callbacks run.
    local.guard.reason = lambda **_: None
    assert local.guard.arm()
    other_status = node.create_publisher(GoalStatusArray, f'/{robot}/other_action/status',
                                         qos_profile_action_status_default)
    until(executor, lambda: local.follow_cancel.service_is_ready() and
          local.follow_result.service_is_ready() and local.pause.service_is_ready() and
          node.count_publishers(supervision.endpoint(robot, 'status')) == 1 and
          other_status.get_subscription_count() == 1, 'guard graph discovery')
    uuid = uuid4().hex
    identity = dict(robot='tb1', request_uuid=uuid, token=2)
    with TemporaryDirectory(prefix='exp03-fp-') as directory, ThreadPoolExecutor(max_workers=1) as socket_worker:
        path = Path(directory) / 'a0-safety.sock'
        registry = FollowPathRegistry(path, session, {1: local})
        safety = FollowPathSafetyClient(path, session)
        timer = node.create_timer(0.002, registry.poll)
        try:
            def ack(row, kind):
                return result(executor, socket_worker.submit(safety.call, row, kind), f'safety ACK {kind}')

            registration = ack(identity, 'request')
            assert registration['ok'] and registration['registered'] and registration['action'] == 'follow_path'
            pending = client.send_goal_async(path_goal('delayed'), goal_uuid=uuid_msg(uuid))
            until(executor, stub.delay_entered.is_set, 'server receives gated SendGoal')
            assert not pending.done() and uuid in local.owned and uuid not in local.accepted
            contender = ack(dict(identity, request_uuid=uuid4().hex, token=3), 'request')
            assert not contender['ok'] and contender['reason'] == 'previous_motion_UUID_unresolved'
            wrong = GoalStatus(status=GoalStatus.STATUS_SUCCEEDED)
            wrong.goal_info.goal_id = uuid_msg(uuid)
            other_status.publish(GoalStatusArray(status_list=[wrong]))
            # A second subscriber confirms that the wrong-action sample really traveled.
            wrong_samples = []
            witness = node.create_subscription(GoalStatusArray, f'/{robot}/other_action/status',
                                               wrong_samples.append, qos_profile_action_status_default)
            until(executor, lambda: wrong_samples and wrong_samples[-1].status_list == [wrong],
                  'wrong-action terminal witness')
            assert uuid in local.owned and uuid not in local.terminals
            node.destroy_subscription(witness)
            local.stop('test permission revoked before DDS acceptance', publish_fault=False)
            until(executor, lambda: stub.pauses, 'typed pause of the isolated stub')
            assert stub.pauses == [ManageLifecycleNodes.Request.PAUSE] and uuid not in stub.canceled
            assert node.zero_writes and node.count_publishers('/tb1/cmd_vel') == 0
            stub.release_acceptance.set()
            goal = result(executor, pending, 'late typed SendGoal response')
            assert goal.accepted and bytes(goal.goal_id.uuid).hex() == uuid
            response = result(executor, goal.get_result_async(), 'client terminal for late goal')
            assert response.status == GoalStatus.STATUS_CANCELED and isinstance(response.result, FollowPath.Result)

            def recorded(kind, **fields):
                return any(row.get('kind') == kind and row.get('action') == 'follow_path'
                           and row.get('uuid') == uuid and all(row.get(k) == v for k, v in fields.items())
                           for row in local.records)

            until(executor, lambda: recorded('actual_local_GetResult', status=GoalStatus.STATUS_CANCELED),
                  'independent guard GetResult')
            assert recorded('actual_local_follow_path_status', status=GoalStatus.STATUS_EXECUTING) or any(
                recorded('actual_local_follow_path_status', status=status)
                for status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_CANCELING))
            assert recorded('actual_local_cancel_requested')
            assert recorded('actual_local_cancel_response', return_code=CancelGoal.Response.ERROR_NONE,
                            goals_canceling=[uuid]), local.records
            assert stub.canceled.count(uuid) == 1 and uuid not in local.owned
            assert local.terminals[uuid] == GoalStatus.STATUS_CANCELED
            # Report the actual HQ observations only after the guard has independently drained.
            assert ack(dict(identity, accepted=True, accepted_uuid=uuid), 'response')['event_observed']
            assert ack(dict(identity, raw_status=response.status), 'result')['event_observed']
            assert registry.snapshot()['owned_unknown_or_active'] == {'1': []}
        finally:
            node.destroy_timer(timer)
            registry.close()
    return dict(uuid=uuid, registration_action=registration['action'], cancel_code=0,
                terminal_status=response.status, independent_get_result=True, late_acceptance=True,
                wrong_action_ignored=True, second_registration_denied=True, pause_stub=True)


def main():
    os.environ['ROS_DOMAIN_ID'] = str(DOMAIN)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    server_context, client_context = Context(), Context()
    server_context.init(args=[], domain_id=DOMAIN)
    client_context.init(args=[], domain_id=DOMAIN)
    assert server_context.get_domain_id() == client_context.get_domain_id() == DOMAIN
    robot = 'exp03_fp_' + uuid4().hex[:10]
    server = Node('stub', namespace=f'/{robot}', context=server_context)
    observer = Observer(client_context, robot)
    guard = GuardNode(client_context, robot)
    client = ActionClient(observer, FollowPath, f'/{robot}/follow_path')
    stub = Stub(server, robot)
    service_executor = MultiThreadedExecutor(num_threads=3, context=server_context)
    service_executor.add_node(server)
    spinner = Thread(target=service_executor.spin)
    executor = SingleThreadedExecutor(context=client_context)
    executor.add_node(observer)
    executor.add_node(guard)
    spinner.start()
    try:
        report = dict(domain=DOMAIN, localhost_only=True,
                      supervisor=supervisor_test(executor, observer, client, robot),
                      guard=guard_test(executor, guard, client, stub, robot))
    finally:
        stub.release_acceptance.set()
        service_executor.shutdown(timeout_sec=2 * TIMEOUT + 1)
        spinner.join()
        executor.shutdown()
        client.destroy()
        stub.server.destroy()
        for node in (guard, observer, server):
            node.destroy_node()
        client_context.shutdown()
        server_context.shutdown()
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
