"""Focused shutdown integration and native Humble action protocol tests."""

from collections import Counter
import os
import sys
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import follow_path_supervisor as supervisor


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'workspace/rl02'))
from execution_evidence import request_closure

try:
    import rclpy
except ImportError:
    rclpy = None


UUID = 'f0' * 16
REQUEST = dict(kind=supervisor.REQUEST, robot='tb1', token=7, request_uuid=UUID,
               action='follow_path', action_endpoint='/tb1/follow_path')


class RunnerSeamTest(unittest.TestCase):
    def test_adds_gate_in_place_and_keeps_original_cancel_pause_and_closure(self):
        trace = []
        cancel_type = object()
        journal = ([REQUEST], [])

        class Observer:
            def __init__(self):
                self.active_goals = {'tb1': set()}
                self.statuses = {'tb1': set()}
                self.controller_directory = 'controller'

            def call(self, _service_type, name, _request, timeout=6):
                trace.append(name)

            def stop_motion(self):
                self.phase = 'stop'
                for robot in supervisor.ROBOTS:
                    self.call(cancel_type, f'/{robot}/navigate_to_pose/_action/cancel_goal', None)
                self.call(object(), 'native PAUSE', None)
                return runner.original.request_closure([REQUEST], self.statuses, self.active_goals, True)['closed']

        extension = Mock(cancel_type=cancel_type)
        extension.cancel.side_effect = lambda rows, errors: trace.append(('FollowPath', rows, errors))
        extension.closure.return_value = {'closed': False}
        runner = SimpleNamespace(NetworkObserver=Observer, original=SimpleNamespace(
            request_closure=request_closure, read_controller_records=Mock(return_value=journal)))
        with patch.dict(os.environ, {'NET01_DIRECT_REFERENCE': '1'}), patch.object(
                supervisor, 'FollowPathSupervisor', return_value=extension):
            supervisor.install(runner)
            self.assertNotIn('follow_path', runner.original.request_closure([], {}, {}, True))
            node = runner.NetworkObserver()
        self.assertFalse(node.stop_motion())
        self.assertEqual(trace, [*[f'/{r}/navigate_to_pose/_action/cancel_goal' for r in supervisor.ROBOTS],
                                 ('FollowPath', *journal), 'native PAUSE'])
        extension.begin_stop.assert_called_once()
        runner.original.read_controller_records.assert_called_once_with('controller')
        extension.closure.return_value = {'closed': True}
        final = runner.original.request_closure([REQUEST], node.statuses, node.active_goals, True)
        self.assertTrue(final['closed'])
        self.assertEqual(final['requests'], 0)
        navigate = {key: REQUEST[key] for key in ('kind', 'robot', 'token', 'request_uuid')}
        self.assertFalse(runner.original.request_closure([navigate], node.statuses, node.active_goals, True)['closed'])
        node.active_goals['tb1'].add(UUID)
        self.assertFalse(runner.original.request_closure([], node.statuses, node.active_goals, True)['closed'])

    def test_journal_action_and_identity_are_strict(self):
        response = dict(REQUEST, kind=supervisor.RESPONSE, accepted=True, accepted_uuid=UUID)
        result = dict(REQUEST, kind=supervisor.RESULT, raw_status=5)
        _, replies, results, errors = supervisor._dispatch_records([
            dict(REQUEST, action=None, action_endpoint=None), REQUEST,
            dict(response, accepted_uuid='ab' * 16), dict(result, token=8),
            dict(result, action_endpoint='/tb2/follow_path'),
            response, result,
        ], ('tb1',))
        self.assertEqual(replies, {('tb1', UUID): True})
        self.assertEqual(results, {('tb1', UUID): 5})
        self.assertEqual(len(errors), 3)

    def test_rooms_children_keep_distinct_wire_requests_under_one_parent(self):
        evidence = dict(REQUEST, schema='exp03-exploration-child-v1')
        second = '2b' * 16
        rows = [
            dict(evidence, kind='exp03_exploration_child_prepared', request_uuid='ab' * 16),
            dict(evidence, kind='exp03_exploration_child_sending'),
            dict(evidence, kind='exp03_exploration_child_response', accepted=True, accepted_uuid=UUID),
            dict(evidence, kind='exp03_exploration_child_result', raw_status=4),
            dict(evidence, kind='exp03_exploration_child_sending', request_uuid=second),
            dict(evidence, kind='exp03_exploration_child_response', request_uuid=second, accepted=False),
        ]
        requests, replies, results, errors = supervisor._dispatch_records(rows, ('tb1',))
        self.assertEqual(requests, {('tb1', UUID): 7, ('tb1', second): 7})
        self.assertEqual(replies, {('tb1', UUID): True, ('tb1', second): False})
        self.assertEqual(results, {('tb1', UUID): 4})
        self.assertEqual(errors, [])


@unittest.skipUnless(rclpy is not None, 'run with net01/ros-python.sh for native Humble DDS')
class NativeActionTest(unittest.TestCase):
    def test_native_preflight_cancel_feedback_result_and_unknown(self):
        from nav2_msgs.action import FollowPath, NavigateToPose
        from rclpy.action import ActionClient, ActionServer, CancelResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.task import Future
        from unique_identifier_msgs.msg import UUID as ROSUUID

        class Observer(Node):
            def __init__(self, context):
                super().__init__('test_follow_path_observer', context=context)
                self.subscriptions_kept = []
                self.counts, self.records = Counter(), []
                self.zero_calls = 0

            def event(self, kind, **fields):
                self.records.append(dict(kind=kind, **fields))

            def seen(self, key):
                self.counts[key] += 1

            def stop_zeros(self):
                self.zero_calls += 1

        context = Context()
        rclpy.init(context=context, domain_id=163)
        self.addCleanup(context.shutdown)
        observer = Observer(context)
        self.addCleanup(observer.destroy_node)
        nav = Node('controller_server', namespace='/tb1', context=context)
        self.addCleanup(nav.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        self.addCleanup(executor.shutdown)
        executor.add_node(observer)
        executor.add_node(nav)

        def until(predicate):
            deadline = time.monotonic() + 4.
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
            self.assertTrue(predicate())

        action = supervisor.FollowPathSupervisor(observer, ('tb1',))
        action.spin_once = lambda _observer, timeout_sec: executor.spin_once(timeout_sec=timeout_sec)
        handles = []
        finish = Future(executor=executor)

        async def follow(handle):
            handles.append(handle)
            handle.publish_feedback(FollowPath.Feedback(distance_to_goal=2.5, speed=.125))
            await finish
            return FollowPath.Result()

        def navigate(handle):
            handle.succeed()
            return NavigateToPose.Result()

        group = ReentrantCallbackGroup()
        path_server = ActionServer(nav, FollowPath, 'follow_path', follow,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT, callback_group=group)
        self.addCleanup(path_server.destroy)
        nav_server = ActionServer(nav, NavigateToPose, 'navigate_to_pose', navigate, callback_group=group)
        self.addCleanup(nav_server.destroy)
        path_client = ActionClient(nav, FollowPath, 'follow_path', callback_group=group)
        self.addCleanup(path_client.destroy)
        nav_client = ActionClient(nav, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self.addCleanup(nav_client.destroy)
        until(lambda: path_client.server_is_ready() and nav_client.server_is_ready())
        action.cancel([], [])
        self.assertTrue(action.closure(True)['closed'], action.closure(True))

        ros_uuid = ROSUUID(uuid=list(bytes.fromhex(UUID)))
        navigate_response = nav_client.send_goal_async(NavigateToPose.Goal(), goal_uuid=ros_uuid)
        until(navigate_response.done)
        navigate_result = navigate_response.result().get_result_async()
        until(navigate_result.done)
        self.assertEqual(navigate_result.result().status, 4)
        self.assertEqual(action.closure(True)['terminal_evidence'], [])

        response = path_client.send_goal_async(FollowPath.Goal(), goal_uuid=ros_uuid)
        until(response.done)
        self.assertTrue(response.result().accepted)
        until(lambda: bool(action.feedback_seen and action.status_states))
        self.assertIn(('tb1', UUID), action.feedback_seen)
        self.assertTrue(action.status_states['tb1', UUID].intersection((1, 2)))
        feedback, = [row for row in observer.records if row['kind'] == 'follow_path_action_feedback']
        self.assertEqual((feedback['topic'], feedback['goal'], feedback['remaining'], feedback['speed']),
                         ('/tb1/follow_path/_action/feedback', UUID, 2.5, .125))
        action.begin_stop()
        action.cancel([REQUEST], [])
        self.assertEqual(action.cancel_outcomes['tb1']['goal_ids'], [UUID])
        self.assertEqual(action.closure(True)['unterminated_UUIDs'], {'tb1': [UUID]})
        self.assertFalse(action.closure(True)['closed'])
        handles[0].canceled()
        finish.set_result(None)
        until(lambda: len(action.terminals.get(('tb1', UUID), ())) == 2)
        self.assertEqual(action.terminals['tb1', UUID], {(5, 'status'), (5, 'get_result')})
        self.assertTrue(action.closure(True)['closed'])
        self.assertFalse(action.closure(False)['closed'])
        self.assertGreater(observer.zero_calls, 0)

        missing = '11' * 16
        unknown = dict(REQUEST, request_uuid=missing)
        action.begin_stop()
        action.cancel([REQUEST, unknown, dict(unknown, kind=supervisor.RESULT, raw_status=4)], [])
        until(lambda: any(row['kind'] == 'follow_path_get_result' and row['goal'] == missing
                          and row['status'] == 0 for row in observer.records))
        self.assertEqual(action.closure(True)['unterminated_UUIDs'], {'tb1': [missing]})
        self.assertFalse(action.closure(True)['closed'])
