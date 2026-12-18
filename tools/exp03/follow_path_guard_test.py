"""Focused A0 FollowPath tests without simulation or a real robot."""

from concurrent.futures import Future
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
from types import SimpleNamespace
import os
import time
import unittest
from unittest.mock import patch

from action_msgs.msg import GoalStatus, GoalStatusArray

from . import follow_path_guard as guard


SESSION = 17
UUID = '11' * 16
OTHER_UUID = '22' * 16


class Client:
    def __init__(self, typ, endpoint):
        self.srv_type, self.endpoint = typ, endpoint
        self.requests, self.futures = [], []
        self.ready = True

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        future = Future()
        self.requests.append(request)
        self.futures.append(future)
        return future


class Node:
    def __init__(self):
        self.clients, self.publishers, self.subscriptions = {}, {}, {}

    def create_client(self, typ, endpoint):
        client = Client(typ, endpoint)
        self.clients[endpoint] = client
        return client

    def create_publisher(self, typ, endpoint, qos):
        rows = []
        self.publishers[endpoint] = rows
        return SimpleNamespace(publish=rows.append)

    def create_subscription(self, typ, endpoint, callback, qos):
        sub = SimpleNamespace(callback=callback, topic_name=endpoint)
        self.subscriptions[endpoint] = sub
        return sub

    def count_publishers(self, endpoint):
        return int(endpoint in self.subscriptions)

    def create_timer(self, period, callback, **kwargs):
        return SimpleNamespace(period=period, callback=callback)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10))


def status(uuid, value):
    item = GoalStatus(status=value)
    item.goal_info.goal_id.uuid = list(bytes.fromhex(uuid))
    return GoalStatusArray(status_list=[item])


class FollowPathTest(unittest.TestCase):
    def setUp(self):
        self.node = Node()
        self.stop = guard.FollowPathLocalStop(self.node, 1, SESSION)
        self.stop.guard.may_send_goal = lambda: not self.stop.guard.fault and not self.stop.guard.halted
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.registry = guard.FollowPathRegistry(Path(self.tmp.name) / 'new.sock', SESSION, {1: self.stop})
        self.addCleanup(self.registry.close)

    def request(self, kind='request', action=guard.FOLLOW, uuid=UUID, token=2, **data):
        fields = dict(session_id=SESSION, robot=1, uuid=uuid, kind=kind, token=token,
                      deadline_ns=time.monotonic_ns()+100_000_000, **data)
        if action is not None:
            fields['action'] = action
        return self.registry.process(fields)

    def wire_call(self, registry, uuid):
        end = Event()

        def serve():
            while not end.is_set():
                registry.poll()
                end.wait(.0005)

        poller = Thread(target=serve)
        poller.start()
        try:
            return guard.FollowPathSafetyClient(registry.path, SESSION).call(
                dict(robot='tb1', request_uuid=uuid, token=2), 'request')
        finally:
            end.set()
            poller.join()

    def test_socket_ack_echo_and_legacy_gate_cannot_admit_follow_path(self):
        reply = self.wire_call(self.registry, UUID)
        self.assertTrue(reply['ok'] and reply['registered'])
        self.assertEqual(reply['action'], guard.FOLLOW)
        self.assertEqual(self.registry.snapshot()['owned_unknown_or_active'], {'1': [UUID]})
        legacy = guard.SafetyRegistry(Path(self.tmp.name) / 'legacy.sock', SESSION,
                                      {1: guard.A0LocalStop(Node(), 1, SESSION)})
        self.addCleanup(legacy.close)
        legacy.guards[1].guard.may_send_goal = lambda: True
        with self.assertRaisesRegex(ValueError, 'ACK identity or action mismatch'):
            self.wire_call(legacy, OTHER_UUID)

    def test_endpoint_isolation_and_per_robot_handoff(self):
        self.assertTrue(self.request(action=None, uuid=OTHER_UUID)['registered'])
        self.assertEqual(self.request()['reason'], 'previous_motion_UUID_unresolved')
        self.stop.observe_follow_status(status(OTHER_UUID, 4))
        self.assertIn(OTHER_UUID, self.stop.owned)
        self.assertTrue(self.request('result', action=None, uuid=OTHER_UUID, raw_status=4)['event_observed'])
        self.assertTrue(self.request()['registered'])
        self.assertEqual(self.request()['reason'], 'duplicate_registration_not_a_send_permit')
        self.assertEqual(self.request('result', action=None, raw_status=4)['reason'], 'UUID_action_mismatch')
        self.assertEqual(self.request('result', token=3, raw_status=4)['reason'], 'unregistered_UUID_or_token')
        self.assertFalse(self.request('result', raw_status=2)['ok'])
        self.stop.observe_status(status(UUID, 4))
        self.assertIn(UUID, self.stop.owned)
        self.stop.observe_follow_status(status(UUID, 4))
        self.assertFalse(self.stop.owned)
        self.assertEqual(self.stop.terminals[UUID], 4)
        self.assertTrue(self.request('response', accepted=True, accepted_uuid=UUID)['event_observed'])
        self.stop.observe_follow_status(status(UUID, 2))
        self.assertFalse(self.stop.owned)

    def test_armed_stop_zero_pause_then_late_status_cancels_exact_follow_uuid(self):
        self.assertTrue(self.request()['registered'])
        self.stop.stop('test shutdown', publish_fault=False)
        zero, = self.node.publishers['/tb1/cmd_vel']
        self.assertEqual((zero.linear.x, zero.angular.z), (0., 0.))
        pause, = self.stop.pause.requests
        self.assertEqual(pause.command, self.stop.Manage.Request.PAUSE)
        self.assertFalse(self.stop.follow_cancel.requests)
        self.assertIn(UUID, self.stop.owned)
        self.stop.observe_follow_status(status(OTHER_UUID, 2))
        self.stop.observe_follow_status(status(UUID, 2))
        self.stop.observe_follow_status(status(UUID, 3))
        cancel, = self.stop.follow_cancel.requests
        self.assertEqual(bytes(cancel.goal_info.goal_id.uuid).hex(), UUID)
        self.assertFalse(self.stop.cancel.requests)
        self.stop.follow_cancel.futures[0].set_result(SimpleNamespace(return_code=0, goals_canceling=[cancel.goal_info]))
        result, = self.stop.follow_result.requests
        self.assertEqual(bytes(result.goal_id.uuid).hex(), UUID)
        self.assertIn(UUID, self.stop.owned)
        self.stop.follow_result.futures[0].set_result(SimpleNamespace(status=5))
        self.assertFalse(self.stop.owned)
        self.assertEqual(self.stop.terminals[UUID], 5)
        rows = [r for r in self.stop.records if r['kind'] == 'actual_local_GetResult']
        self.assertEqual([(r['uuid'], r['action'], r['status']) for r in rows], [(UUID, guard.FOLLOW, 5)])

    def test_late_hq_response_and_missing_endpoints(self):
        self.stop.follow_result.ready = False
        self.assertEqual(self.request()['reason'], 'follow_path_guard_endpoints_unavailable')
        self.stop.follow_result.ready = True
        self.assertTrue(self.request()['registered'])
        self.stop.guard.trip('test fault')
        self.assertTrue(self.request('response', accepted=True, accepted_uuid=UUID)['event_observed'])
        self.assertEqual(len(self.stop.follow_cancel.requests), 1)
        self.assertIn(UUID, self.stop.owned)

    def test_opt_in_installs_only_a0_gateway_factories(self):
        import a0_gateway

        with patch.dict(os.environ, NET01_DIRECT_REFERENCE='1', NET01_MODE='A'), \
                patch.object(a0_gateway, 'A0LocalStop'), patch.object(a0_gateway, 'SafetyRegistry'):
            guard.install_gateway()
            self.assertIs(a0_gateway.A0LocalStop, guard.FollowPathLocalStop)
            self.assertIs(a0_gateway.SafetyRegistry, guard.FollowPathRegistry)
        with patch.dict(os.environ, NET01_DIRECT_REFERENCE='0', NET01_MODE='A'):
            with self.assertRaisesRegex(ValueError, 'ROS-direct A0'):
                guard.install_gateway()


if __name__ == '__main__':
    unittest.main()
