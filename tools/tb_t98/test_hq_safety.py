"""F1/A2/C0, typed Action receipts and a local DDS map fixture. No motion."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np
from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.task import Future
from rclpy.time import Time

from tools.tb_compare import hq
from tools.exp04 import adapter
from tools.exp05.assignment import select_joint
from candidate_clearance import candidate_costmap_scope
from check_timeout_wiring import setup
from headquarters import GZHeadquarters
from mock_ros import MockHandle
from multi_robot_exploration.allocation import Allocator, KEEP, WAIT
from multi_robot_exploration.control import HeadquartersControl
from room_coordination import route_admission
from ros_policy import CheckpointHeadquarters
from .cadence import HQ_REVISION
from .hq_safety import CancelGuard, install_hq, map_headquarters


class AdmissionTests(unittest.TestCase):
    def make_node(self, revision=HQ_REVISION):
        class TestAllocator(Allocator):
            pass
        route_admission.install_allocator(TestAllocator)
        adapter.install_allocator(TestAllocator, 'F1')
        cells = np.zeros((62, 82), dtype=int)
        cells[:, :5] = cells[:, -5:] = -1
        self.events = []
        a = self.a = TestAllocator(candidate_mode='rl04_approach_v2', emit=self.events.append,
            local_navigation_grid=lambda robot, m: cells, navigation_path_budget_m=23.4)
        a.initial_route_conflicts = (.442, .55)
        a.update_map(cells, .05, (0., 0.), 25.)
        a.tick(25.)
        for robot, x in zip(a.robots, (1., 2., 3.)):
            a.update_robot(robot, (x, 1.55, 0.), 25., (0., 0., 0.))
        own = {r: OccupancyGrid() for r in a.robots}
        for grid in own.values():
            grid.header.stamp.sec = 25
        self.subs = {}
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        self.node = SimpleNamespace(allocator=a, lock=threading.RLock(), local_maps=own, hq_revision=revision,
            shared_navigation_map_active=False, now=lambda: a.now,
            get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=a.now)),
            _nav2_goal_guard=SimpleNamespace(requests={}), record=self.events.append,
            create_subscription=lambda typ, topic, callback, depth: self.subs.update({topic:callback}),
            subscriptions_kept=[], tf={'tb3':Mock(lookup_transform=Mock(return_value=transform))},
            goal_response_callback=Mock(), goal_result_callback=Mock(), create_timer=Mock())
        install_hq(self.node, .5)

    def decide(self):
        with candidate_costmap_scope(.25):
            obs = dict(self.a.get_observation(), joint_assignment_rule='maximum-participation-v1')
        self.observation = obs
        return select_joint(obs, 'A2')[0].choices

    def test_routes_before_shared_switch(self):
        self.make_node()
        self.a.history.append(dict(robot='tb1', status='succeeded'))
        self.decide()
        self.assertTrue(any(e['kind']=='room_counterflow_conflicts' for e in self.events))
        r = self.a.robots['tb3']
        r.state, r.token, r.uuid, r.target = 'active', 1, 'a3', (3.8, 1.55)
        self.node._nav2_goal_guard.requests['tb3'] = dict(token=1, uuid='a3', xy=r.target, frame='map')
        self.node._observe_active_route_goal_accepted(dict(robot='tb3', token=1, uuid='a3'))
        self.assertEqual(self.decide(), (WAIT, WAIT, KEEP))
        msg = NavPath()
        msg.header.frame_id, msg.header.stamp.sec = 'map', 25
        goal = PoseStamped()
        goal.pose.position.x, goal.pose.position.y = r.target
        msg.poses = [goal]
        self.subs['/tb3/plan'](msg)
        self.node.local_maps['tb2'].header.stamp.sec = 20
        first, second, third = self.decide()
        self.assertGreaterEqual(first, 0)
        self.assertEqual((second, third), (WAIT, KEEP))
        self.assertFalse(self.node.shared_navigation_map_active)
        self.assertTrue(any(e['kind']=='active_route_guard_candidate' for e in self.events))
        self.a.tick(27.01)
        r.stamp = self.a.now
        self.assertEqual(self.decide(), (WAIT, WAIT, KEEP))

    def test_legacy_stale_central_or_own_map(self):
        self.make_node(revision=None)
        self.a.map['stamp'] = 20.
        self.assertEqual(self.decide(), (WAIT, WAIT, WAIT))
        self.a.map['stamp'] = 25.
        self.node.local_maps['tb2'].header.stamp.sec = 20
        self.assertEqual(self.decide(), (WAIT, WAIT, WAIT))
        self.node.local_maps['tb2'].header.stamp.sec = 25
        self.assertTrue(any(c >= 0 for c in self.decide()))

    def test_first_all_idle_slot_and_stale_local_maps(self):
        self.make_node()
        # The two current robots' opposing routes conflict within the
        # original .442 m prefixes. The stale robot must not veto both.
        self.a.update_robot('tb2', (3., 1.55, 0.), 25., (0., 0., 0.))
        self.a.update_robot('tb3', (2., 1.55, 0.), 25., (0., 0., 0.))
        self.node.local_maps['tb2'].header.stamp.sec = 11
        first, second, third = self.decide()
        self.assertEqual(second, WAIT)
        self.assertGreaterEqual(min(first, third), 0)
        self.assertEqual(self.observation['initial_route_length_m'], .442)
        robots = [c['robot'] for c in self.observation['candidates']]
        pairs = self.observation['initial_route_candidate_conflicts']
        self.assertIn(('tb1','tb3'), [(robots[a],robots[b]) for a,b in pairs])
        self.assertNotIn((first, third), pairs)
        self.assertFalse(any(e['kind']=='room_counterflow_conflicts' for e in self.events))
        self.node.local_maps['tb3'].header.stamp.sec = 11
        first, second, third = self.decide()
        self.assertEqual((second, third), (WAIT, WAIT))
        self.assertGreaterEqual(first, 0)
        self.a.map['stamp'] = 20.
        self.assertEqual(self.decide(), (WAIT, WAIT, WAIT))

    def test_shared_map_timeout_and_recovery(self):
        self.make_node()
        self.node.shared_navigation_map_active = True
        self.node.shared_navigation_map_topics = {r:f'/{r}/shared_navigation/link_map' for r in self.a.robots}
        self.node.shared_navigation_maps = dict(self.node.local_maps)
        self.node.shared_navigation_maps.pop('tb2')
        self.assertEqual(self.decide()[1], WAIT)
        x = OccupancyGrid()
        self.node.shared_navigation_maps['tb2'] = x
        x.header.stamp.sec = 20
        first, second, third = self.decide()
        self.assertEqual(second, WAIT)
        self.assertGreaterEqual(min(first, third), 0)
        x.header.stamp.sec = 21  # inclusive 4 s source-age boundary
        self.decide()
        self.assertTrue(any(self.observation['action_mask'][1]))


class MapHistoryTests(unittest.TestCase):
    def test_late_reader_drains_retained_d0_maps_with_unchanged_cells(self):
        from consumer_trace import metadata_executor
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from topic_wire import flows, qos

        context = Context()
        context.init(args=[], domain_id=107, initialize_logging=False)
        self.addCleanup(context.shutdown)
        writer = Node('hq_map_writer_fixture', context=context)
        self.addCleanup(writer.destroy_node)
        pub = writer.create_publisher(OccupancyGrid, '/tb2/map', qos(flows()[41]))
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width, grid.info.height = 255, 138
        grid.data = [0] * (255*138)
        for stamp in range(10,20):
            grid.header.stamp.sec = stamp
            pub.publish(grid)

        class Reader(Node):
            def __init__(self, checkpoint, expected_sha256, directory):
                super().__init__('hq_map_reader_fixture', context=context)
                self.lock = threading.RLock()
                self.tf, self.local_maps = {}, {}
                self.allocator, self.policy = Allocator(), Mock()
                latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.create_subscription(OccupancyGrid, '/tb2/map',
                    lambda m: HeadquartersControl.local_map_callback(self, m, 'tb2'), latched)
                self.shared = self.create_subscription(OccupancyGrid, '/tb2/shared_navigation/link_map',
                                                       lambda m: None, latched)
                self.unchanged = self.create_subscription(OccupancyGrid, '/tb2/local_costmap/costmap',
                                                          lambda m: None, latched)

        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        reader = map_headquarters(Reader)(None, None, Path(tmp.name))
        self.addCleanup(reader.destroy_node)
        self.assertEqual((reader.shared.qos_profile.depth, reader.unchanged.qos_profile.depth), (10, 1))
        executor = metadata_executor(reader)
        executor.add_node(reader)
        self.addCleanup(executor.shutdown)
        deadline = time.monotonic() + 5
        for target in (19,20):
            if target == 20:
                grid.header.stamp.sec = target
                pub.publish(grid)
            while 'tb2' not in reader.local_maps or reader.local_maps['tb2'].header.stamp.sec < target:
                self.assertLess(time.monotonic(), deadline)
                executor.spin_once(timeout_sec=.05)
        received = [row['header_stamp_ns']//10**9 for row in reader._consumer_trace.rows
                    if row['kind']=='hq_input_callback' and row['topic']=='/tb2/map']
        self.assertEqual(received, list(range(10,21)))


class CancellationTests(unittest.TestCase):
    def fixture(self, pending=False):
        node, self.events = setup(MagicMock(), pending=pending)
        self.node = node
        self.clock = SimpleNamespace(nanoseconds=91_000_000_000)
        node.get_clock = lambda: SimpleNamespace(now=lambda: self.clock)
        node.goal_response_callback = lambda *args: CheckpointHeadquarters.goal_response_callback(node, *args)
        self.handle = MockHandle('tb1', 1, node.ledger)
        uuid = bytes(self.handle.goal_id.uuid).hex()
        node.request_uuids = {('tb1', 1): uuid}
        self.state = node.allocator.robots['tb1']
        if not pending:
            self.state.uuid = uuid
            node.goal_handles['tb1'] = self.handle
        self.reply = Future()
        self.handle.cancel_goal_async = Mock(return_value=self.reply)
        self.guard = CancelGuard(node)
        node.goal_result_callback = self.guard.goal_result
        node.dispatch_requested_cancels = self.guard.dispatch
        node.allocator.tick(91.)
        self.guard.dispatch()

    def test_rejected_cancel_blocks_next_dispatch(self):
        self.fixture()
        self.reply.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))
        with self.assertRaisesRegex(RuntimeError, 'cancel returned'):
            self.guard.poll()
        self.assertEqual(self.events[-1]['kind'], 'hq_cancel_fault')
        self.node.send_goal = Mock()
        self.assertEqual(GZHeadquarters.allocate_common(self.node)['state'], 'halted')
        self.node.send_goal.assert_not_called()
        self.assertIs(self.node.goal_handles['tb1'], self.handle)
        self.assertEqual(self.state.state, 'active')

    def test_cancel_without_reply(self):
        self.fixture()
        self.guard.dispatch()
        self.handle.cancel_goal_async.assert_called_once()
        self.clock.nanoseconds += 2_000_000_000
        with self.assertRaisesRegex(RuntimeError, 'cancel_timeout'):
            self.guard.poll()

    def test_wrong_uuid_and_no_terminal(self):
        self.fixture()
        self.reply.set_result(CancelGoal.Response(goals_canceling=[GoalInfo()]))
        with self.assertRaisesRegex(RuntimeError, 'cancel returned'):
            self.guard.poll()
        self.fixture()
        self.reply.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_GOAL_TERMINATED))
        self.guard.poll()
        self.clock.nanoseconds += 2_000_000_000
        with self.assertRaisesRegex(RuntimeError, 'terminal_timeout'):
            self.guard.poll()

    def test_late_accept_retains_handle_until_real_terminal(self):
        self.fixture(pending=True)
        accepted = Future()
        accepted.set_result(self.handle)
        self.guard.goal_response('tb1', 1, accepted)
        self.handle.cancel_goal_async.assert_called_once()
        goal = GoalInfo()
        goal.goal_id.uuid = list(self.handle.goal_id.uuid)
        self.reply.set_result(CancelGoal.Response(goals_canceling=[goal]))
        self.guard.poll()
        self.assertIs(self.node.goal_handles['tb1'], self.handle)
        self.assertEqual(self.state.uuid, self.node.request_uuids['tb1', 1])
        self.handle.complete(5)
        self.assertEqual(self.state.state, 'idle')
        self.assertFalse(self.guard.pending)
        self.assertNotIn('tb1', self.node.goal_handles)


class BootstrapTests(unittest.TestCase):
    def test_safe_cadences_and_legacy(self):
        import active_route_guard
        import consumer_trace
        import fixed_startup
        original = active_route_guard.install_active_route_guard
        traced = consumer_trace.traced_headquarters
        ready = dict(exp02=dict(phase='tb_compare'), exp05_maps=dict(
            frontier_variant='F1', assignment_variant='A2', coordination_variant='C0'))
        template = json.loads(Path('inputs/navigation-stage-v3/template.json').read_text())
        from execution_profile import load_profile
        profile = load_profile(template['network']['execution_profile'])

        def bootstrap():
            self.assertIs(active_route_guard.install_active_route_guard, install_hq if period else original)
            self.assertIs(consumer_trace.traced_headquarters, map_headquarters if revision else traced)
            return fixed_startup.install_startup_gate(None, profile)

        for period, revision in ((None,None), (2,None), (5,None), (2,HQ_REVISION), (5,HQ_REVISION)):
            if period:
                ready['tb_t98'] = dict(motion_revision='waffle-safe-v1', decision_period_s=period)
                if revision:
                    ready['tb_t98']['hq_revision'] = revision
            with (patch.dict(os.environ, EXP02_READY='fixture'),
                  patch.object(Path, 'read_text', return_value=json.dumps(ready)),
                  patch.object(hq.maps_hq, 'main', bootstrap),
                  patch.object(fixed_startup, 'install_startup_gate', lambda node, p:p['startup_contract'])):
                startup = hq.main()
            self.assertEqual(startup['first_decision_ns'], (20+(period or 5))*10**9)
            self.assertEqual(startup['decision_period_ns'], (period or 5)*10**9)
