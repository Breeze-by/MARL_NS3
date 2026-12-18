"""Isolated Humble tests for the EXP-03 FollowPath HQ entry."""

from concurrent.futures import Future
from copy import deepcopy
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from action_msgs.msg import GoalStatus
from a0_runtime import SafetyAdmissionError, install_hq_record_hook
from fixed_startup import FixedStartupGate
from geometry_msgs.msg import PointStamped, TransformStamped
from multi_robot_exploration.allocation import Allocator
from multi_robot_exploration.control import HeadquartersControl
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer

from tools.exp03 import follow_path_dispatch as dispatch
from tools.exp03.follow_path_workorder import build
from tools.exp03.follow_path_supervisor import _dispatch_records


def sim_time(g):
    return Time(nanoseconds=round(g * dispatch.base.fixed.NS))


def map_grid(g, yaw=0.):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp = sim_time(g).to_msg()
    grid.info.resolution = .10
    grid.info.width = grid.info.height = 80
    grid.info.origin.position.x = grid.info.origin.position.y = -4.
    grid.info.origin.orientation.z = math.sin(yaw/2)
    grid.info.origin.orientation.w = math.cos(yaw/2)
    grid.data = [0] * 6400
    return grid


def set_cell(grid, cell, value):
    col, row = cell
    grid.data[row*grid.info.width+col] = value


class Client:
    def __init__(self, node, action_type, name):
        self.node, self.action_type, self.name = node, action_type, name

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, goal_uuid):
        uuid = bytes(goal_uuid.uuid).hex()
        acks = self.node.events_of('a0_safety_ack')
        assert (acks[-1]['safety_ack']['action'], acks[-1]['request_uuid']) == ('follow_path', uuid)
        future = Future()
        self.node.sends.append((goal, goal_uuid, future))
        return future


class Headquarters:
    def __init__(self, directory, workorder):
        self.t = 55.
        self.rows, self.sends, self.legacy, self.cancels, self.wire = [], [], [], [], []
        self.lock = RLock()
        self.goal_handles, self.request_uuids = {}, {}
        self.subscriptions_kept, self.subscribers = [], {}
        self.events = SimpleNamespace(name=str(Path(directory) / 'allocation-events.jsonl'))
        self.allocator = Allocator(dispatch.base.ROBOTS, lambda *_: True, self.record)
        self.allocator.update_map(np.zeros((40, 40)), .25, (-5., -5.), self.t)
        self.allocator.tick(self.t)
        self.pose = {'tb1': (-1.34, .06), 'tb2': (.01, -1.06), 'tb3': (-1.6, 2.8)}
        self.peer_keepout_state = {}
        self.shared_navigation_map_active = True
        self.shared_navigation_map_topics = {r: f'/{r}/shared_nav' for r in self.pose}
        self.local_maps = {r: map_grid(54.) for r in self.pose}
        self.shared_navigation_maps = {r: map_grid(54.) for r in self.pose}
        self.tf = {r: Buffer() for r in self.pose}
        for tf in self.tf.values():
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = 'map', 'merge_map'
            transform.transform.translation.x = .2
            transform.transform.rotation.w = 1.
            tf.set_transform_static(transform, 'test')

        contract = dict(first_decision_ns=25_000_000_000, decision_period_ns=5_000_000_000,
                        decision_permission_end_ns=140_000_000_000)
        startup = FixedStartupGate(self, dict(id='fixture', startup_contract=contract))
        startup.next_slot = 60_000_000_000
        self.send_goal = startup.submit
        path = Path(directory) / 'workorder.json'
        path.write_text(json.dumps(workorder))
        _, _, self.goals = dispatch.base.fixed.load_workorder(path)
        profile = dispatch.load_profile(workorder)
        with patch('rclpy.action.ActionClient', Client):
            self.dispatch = dispatch.FollowPathDispatch(self, startup, self.goals,
                lambda kind, **fields: self.record(dict(kind=kind, sim=self.t, **fields)), profile)
        self.legacy_safety = SimpleNamespace(call=lambda *_: self.fail_unexpected_legacy_wire())
        self.legacy_missing = False
        self.follow_safety = SimpleNamespace(call=self.follow_ack)
        install_hq_record_hook(self, dispatch.EndpointSafety(self.legacy_safety, self.follow_safety))
        self.dispatch.install_record_mirror()
        self.update_pose(self.t, 550)

    def fail_unexpected_legacy_wire(self):
        raise AssertionError('FollowPath reached the legacy safety client')

    def follow_ack(self, row, kind):
        self.wire.append((kind, row['request_uuid']))
        return dict(action='navigate_to_pose' if self.legacy_missing else 'follow_path', ok=True,
                    registered=kind=='request', event_observed=kind!='request')

    def now(self):
        return self.t

    def get_clock(self):
        return SimpleNamespace(now=lambda: sim_time(self.t))

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None)

    def create_timer(self, period, callback):
        return SimpleNamespace(cancel=lambda: None)

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscribers[topic] = (msg_type, callback, qos)
        return topic

    def publish_costmap(self, layer, grid, received):
        old, self.t = self.t, received
        try:
            self.subscribers[f'/tb1/{layer}_costmap/costmap'][1](grid)
        finally:
            self.t = old

    def start_witnesses(self, *, body_offset=0.):
        tf = self.tf['tb1']
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.translation.x = .38
        transform.transform.translation.y = -.26
        transform.transform.rotation.z = math.sin(.17/2.)
        transform.transform.rotation.w = math.cos(.17/2.)
        tf.set_transform_static(transform, 'test')
        inverse = tf.lookup_transform('odom', 'map', sim_time(54.6)).transform
        start = (-1.14+body_offset, .06, 0.)
        x, y, _ = dispatch.planar_pose(*start, inverse.translation.x, inverse.translation.y,
                                       dispatch.planar_yaw(inverse.rotation))
        for source in (54.6, 54.7):
            body = TransformStamped()
            body.header.frame_id, body.child_frame_id = 'odom', 'base_link'
            body.header.stamp = sim_time(source).to_msg()
            body.transform.translation.x, body.transform.translation.y = x, y
            body.transform.translation.z = .01
            body.transform.rotation.w = 1.
            tf.set_transform(body, 'test')
        grids = {'local': map_grid(54.6), 'global': map_grid(54.7)}
        grids['local'].header.frame_id = 'odom'
        for layer, grid in grids.items():
            self.publish_costmap(layer, grid, 54.8)
        return grids

    def record(self, row):
        self.rows.append(row)

    def events_of(self, kind):
        return [row for row in self.rows if row['kind'] == kind]

    def send_goal(self, robot, target, token):
        self.legacy.append((robot, target, token))

    def halt(self, reason):
        self.allocator.stop(reason)

    def dispatch_requested_cancels(self):
        for robot in list(self.goal_handles):
            if self.allocator.robots[robot].cancel_requested:
                self.goal_handles.pop(robot).cancel_goal_async()

    goal_response_callback = HeadquartersControl.goal_response_callback

    def goal_result_callback(self, robot, token, result):
        self.record(dict(kind=dispatch.RESULT, sim=self.t, robot=robot, token=token,
                         request_uuid=self.request_uuids[(robot, token)], raw_status=result.status))
        HeadquartersControl.goal_result_callback(self, robot, token, result)

    def update_pose(self, g, seq, **positions):
        self.t = g
        self.pose.update(positions)
        stamps = dict.fromkeys(self.pose, g-.02)
        self.peer_keepout_state = dict(ready=True, time_contract=dispatch.base.PEER_TIME_CONTRACT,
            odom_receipt_clock_basis=dispatch.base.PEER_ODOM_RECEIPT_CLOCK, sequence=seq, generated_sim=g,
            odom_stamps=stamps, correction_stamps=stamps, poses=self.pose.copy())
        for r, xy in self.pose.items():
            self.allocator.update_robot(r, (*xy, 0.), stamps[r], (0., 0., 0.))

    def reserve(self, goal_id='4'):
        goal = self.dispatch.goals[goal_id]
        self.assert_eligible(goal)
        proposals, _, _ = self.dispatch.apply((goal,))
        self.send_goal(goal.robot, *proposals[goal.robot])
        return goal

    def assert_eligible(self, goal):
        eligible = self.dispatch.eligibility(goal, self.dispatch.fresh(), self.t)
        assert eligible, self.dispatch.waiting

    def accept(self):
        _, uuid, send = self.sends[-1]
        result = Future()
        handle = SimpleNamespace(accepted=True, goal_id=uuid, status=GoalStatus.STATUS_ACCEPTED,
                                 cancel_goal_async=lambda: self.cancels.append(bytes(uuid.uuid).hex()),
                                 get_result_async=lambda: result)
        send.set_result(handle)
        return handle, result


class FollowPathTest(unittest.TestCase):
    def test_parking_requires_exact_second_leg_in_same_measured_exit_lease(self):
        workorder = build('C2')
        config = workorder['follow_path']
        config.update(measured_exit_goal='5', parking_goal='7')
        workorder['goals'][4]['y'] = .82
        config['segments']['5']['waypoints'][-1][1] = .82
        workorder['goals'].append(dict(goal_id='7', robot='tb2', x=-.11, y=1.20, release_g=75))
        resource = workorder['resource_leasing']['resources']['intersection']
        resource.pop('goal_ids')
        resource['goal_chains'] = [['5', '7'], ['4']]
        profile = dispatch.load_profile(workorder)
        self.assertEqual(profile.parking_goal, '7')
        self.assertNotIn('7', profile.segments)
        resource['goal_chains'] = [['5'], ['4'], ['7']]
        with self.assertRaisesRegex(ValueError, 'first measured-exit lease'):
            dispatch.load_profile(workorder)

    def test_reheading_is_scoped_to_the_first_robot_and_requires_its_own_yaw(self):
        workorder = build('C2')
        workorder['goals'].append(dict(goal_id='6', robot='tb2', x=0., y=-1.06, release_g=40))
        workorder['follow_path']['reheading_goal'] = '6'
        with self.assertRaisesRegex(ValueError, 'sealed staging yaw'):
            dispatch.load_profile(workorder)
        workorder['follow_path']['staging_yaws'] = {'6': math.pi / 2}
        self.assertEqual(dispatch.load_profile(workorder).reheading_goal, '6')
        workorder['goals'][-1]['robot'] = 'tb1'
        with self.assertRaisesRegex(ValueError, 'first crosser'):
            dispatch.load_profile(workorder)

    def test_short_exit_is_explicit_and_only_first_lease_may_use_it(self):
        workorder = build('C2')
        workorder['goals'][4]['y'] = .82
        workorder['follow_path']['segments']['5']['waypoints'][-1][1] = .82
        with self.assertRaisesRegex(ValueError, 'exact clear exit'):
            dispatch.load_profile(workorder)
        workorder['follow_path']['measured_exit_goal'] = '4'
        with self.assertRaisesRegex(ValueError, 'first leased'):
            dispatch.load_profile(workorder)
        workorder['follow_path']['measured_exit_goal'] = '5'
        self.assertEqual(dispatch.load_profile(workorder).measured_exit_goal, '5')

    def test_staging_yaw_reaches_native_client_before_logging(self):
        staged = dispatch.FollowPathDispatch.__new__(dispatch.FollowPathDispatch)
        staged.staging_yaws = {'2': math.pi / 2}
        staged.node = SimpleNamespace(allocator=SimpleNamespace(robots={'tb2': SimpleNamespace(token=1)}))
        staged.actions = {('tb2', 1): SimpleNamespace(goal=SimpleNamespace(goal_id='2'))}
        events = []
        staged.record = lambda kind, **fields: events.append((kind, fields))
        goal = NavigateToPose.Goal()
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(.1), math.cos(.1)
        goal.pose.pose.position.x = .3

        def native(request, **kwargs):
            self.assertEqual(events[-1][1]['goal_id'], '2')
            self.assertEqual(request.pose.pose.position.x, .3)
            self.assertAlmostEqual(dispatch.planar_yaw(request.pose.pose.orientation), .2 + math.pi / 2)
            self.assertEqual(kwargs, {'goal_uuid': 'unchanged'})
            return 'native result'

        self.assertEqual(staged.stage_sender('tb2', native)(goal, goal_uuid='unchanged'), 'native result')

    @classmethod
    def setUpClass(cls):
        cls.order = build()

    def node(self, start_body=False):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        order = deepcopy(self.order)
        if start_body:
            order['follow_path']['start_body_exclusion'] = dispatch.START_BODY_VERSION
        return Headquarters(tmp.name, order)

    def test_profile_is_explicit_and_requires_exact_leased_end(self):
        self.assertEqual(set(dispatch.load_profile(build('C2')).segments), {'4', '5'})
        invalid = deepcopy(self.order)
        invalid['goals'][3]['x'] += .01
        with self.assertRaisesRegex(ValueError, 'exact clear exit'):
            dispatch.load_profile(invalid)
        invalid.pop('follow_path')
        with self.assertRaisesRegex(ValueError, 'explicit'):
            dispatch.load_profile(invalid)

    def test_fresh_tf_and_full_rotated_raster(self):
        node = self.node()
        goal = node.dispatch.goals['4']
        path, evidence = node.dispatch.live_path(goal, node.dispatch.fresh())
        self.assertAlmostEqual(path[0][0], -1.14)
        self.assertAlmostEqual(evidence['tf_g'], 54.98)
        shared = map_grid(54., yaw=.2)
        node.shared_navigation_maps['tb1'] = shared
        # Midsegment unknown, with both the staging and destination cells still free.
        xy = dispatch.planar_pose(4.2, 4.11, 0., 0., 0., -.2)
        col, row = (int(value/shared.info.resolution) for value in xy[:2])
        shared.data[row*shared.info.width+col] = -1
        self.assertEqual(node.dispatch.live_path(goal, node.dispatch.fresh())[1]['value'], -1)
        shared.header.stamp = sim_time(52.).to_msg()
        self.assertEqual(node.dispatch.live_path(goal, node.dispatch.fresh())[1]['reason'],
                         'stale_or_mismatched_map')
        node.shared_navigation_maps['tb1'] = map_grid(54.)
        node.tf['tb1'] = Buffer()
        self.assertEqual(node.dispatch.live_path(goal, node.dispatch.fresh())[1]['reason'],
                         'fresh_exact_pose_frame_transform_unavailable')

    def test_humble_pose_scalars_and_independent_reconciliation_cap(self):
        node = self.node()
        node.update_pose(55., 550, tb1=(-1.33550, .06293))
        native = node.allocator.robots['tb1']
        raw = PointStamped()
        raw.point.x, raw.point.y = -1.33547, .06293
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        point = do_transform_point(raw, transform).point
        self.assertIsInstance(point.x, np.float64)
        native.pose = (point.x, point.y, 0.)
        goal = node.dispatch.goals['4']
        node.assert_eligible(goal)
        event, = node.events_of('exp03_follow_path_live_pose')
        self.assertEqual(event['native_types'], ['numpy.float64', 'numpy.float64', 'builtins.float'])
        self.assertEqual(event['producer_xy'], (-1.33550, .06293))
        self.assertAlmostEqual(event['xy_delta_m'], .00003)
        self.assertEqual(event['max_xy_delta_m'], .05)
        self.assertIs(type(event['native_pose'][0]), float)
        self.assertEqual(event['preflight_outcome'], 'corridor_approved')

        for bad, reason in (
            ((point.x, point.y), 'live_pose_invalid_arity'),
            ((np.float64('nan'), point.y, 0.), 'live_pose_nonfinite_or_nonnumeric'),
            (('0', point.y, 0.), 'live_pose_nonfinite_or_nonnumeric'),
            ((point.x + .051, point.y, 0.), 'live_pose_disagrees_with_common_pose'),
        ):
            with self.subTest(reason=reason):
                native.pose = bad
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                self.assertEqual(facts['reason'], reason)
                json.dumps(facts, allow_nan=False)

    def test_start_body_is_opt_in_and_requires_both_costmaps_for_occupied_cell(self):
        cell = (28, 40)
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                node = self.node(enabled)
                goal = node.dispatch.goals['4']
                self.assertEqual(len(node.subscriptions_kept), 4 if enabled else 0)
                set_cell(node.shared_navigation_maps['tb1'], cell, 100)
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                self.assertEqual(facts['cell'], list(cell))
                if not enabled:
                    self.assertNotIn('start_body_exclusion', facts)
                    continue
                self.assertEqual(facts['start_body_exclusion']['costmaps']['local']['reason'],
                                 'costmap_missing')
                grids = node.start_witnesses()
                sample = node.dispatch.start_costmap_samples.pop(('tb1', 'global'))
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                self.assertEqual(facts['start_body_exclusion']['costmaps']['global']['reason'],
                                 'costmap_missing')
                node.publish_costmap('global', sample[0], 54.9)
                set_cell(grids['global'], cell, 40)
                node.reserve()
                event, = node.events_of(dispatch.DEDICATED[dispatch.REQUEST])
                body = event['start_body_exclusion']
                self.assertEqual(event['common_path'][-1], (1.1, .11, 0.))
                self.assertEqual(body['costmaps']['local']['tf_g'], 54.6)
                self.assertEqual(body['costmaps']['global']['received_g'], 54.9)
                excluded, = body['excluded_cells']
                self.assertEqual(excluded['cell'], list(cell))
                self.assertEqual(excluded['costmap_cells']['global'], [[*cell, 40]])
                self.assertGreater(len(excluded['costmap_cells']['local']), 1)
                self.assertEqual(node.shared_navigation_maps['tb1'].data[40*80+28], 100)
                self.assertEqual(grids['global'].data[40*80+28], 40)

    def test_start_body_cannot_bypass_unknown_nonoccupied_partial_or_own_cells(self):
        node = self.node(True)
        goal = node.dispatch.goals['4']
        # A strict route remains usable without any costmap witness.
        self.assertIsNotNone(node.dispatch.live_path(goal, node.dispatch.fresh())[0])
        node.start_witnesses()
        for source, cell, value in (
            ('shared_navigation', (28, 40), -1),
            ('shared_navigation', (28, 40), 1),
            ('shared_navigation', (30, 41), 100),  # Its center is inside, one corner is outside.
            ('shared_navigation', (40, 40), 100),
            ('own_slam', (28, 40), 100),
        ):
            with self.subTest(source=source, cell=cell, value=value):
                maps = node.shared_navigation_maps if source == 'shared_navigation' else node.local_maps
                grid = maps['tb1']
                set_cell(grid, cell, value)
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                self.assertEqual((facts['map_source'], facts['cell'], facts['value']),
                                 (source, list(cell), value))
                self.assertFalse(facts['start_body_exclusion']['excluded_cells'])
                set_cell(grid, cell, 0)

    def test_start_body_denies_stale_or_mismatched_source_receipt_tf_and_pose(self):
        for condition, reason in (
            ('old_source', 'costmap_stale_future_or_wrong_frame'),
            ('old_receipt', 'costmap_stale_future_or_wrong_frame'),
            ('future_source', 'costmap_stale_future_or_wrong_frame'),
            ('future_receipt', 'costmap_stale_future_or_wrong_frame'),
            ('wrong_frame', 'costmap_stale_future_or_wrong_frame'),
            ('missing_exact_tf', 'costmap_source_time_tf_unavailable_or_invalid'),
            ('moved_body', 'costmap_body_disagrees_with_live_start'),
        ):
            with self.subTest(condition=condition):
                node = self.node(True)
                set_cell(node.shared_navigation_maps['tb1'], (28, 40), 100)
                grids = node.start_witnesses(body_offset=.021 if condition == 'moved_body' else 0.)
                local = grids['local']
                local.header.stamp = sim_time({'old_source': 53.99, 'future_source': 55.01,
                                               'missing_exact_tf': 54.95}.get(condition, 54.6)).to_msg()
                if condition == 'wrong_frame':
                    local.header.frame_id = 'map'
                node.publish_costmap('local', local, {'old_receipt': 53.99,
                                                     'future_receipt': 55.01}.get(condition, 54.95))
                goal = node.dispatch.goals['4']
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                self.assertEqual(facts['start_body_exclusion']['costmaps']['local']['reason'], reason)

    def test_start_body_checks_every_overlapping_costmap_cell(self):
        node = self.node(True)
        cell = (28, 40)
        set_cell(node.shared_navigation_maps['tb1'], cell, 100)
        grids = node.start_witnesses()
        goal = node.dispatch.goals['4']
        _, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
        excluded, = facts['start_body_exclusion']['excluded_cells']
        local_corner = excluded['costmap_cells']['local'][-1][:2]
        for layer, target, value in (('local', local_corner, 99), ('local', local_corner, -1),
                                     ('global', cell, 100), ('global', cell, -1)):
            with self.subTest(layer=layer, value=value):
                set_cell(grids[layer], target, value)
                path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
                self.assertIsNone(path)
                block = facts['start_body_exclusion']['blocked_start_cell']
                self.assertEqual((block['reason'], block['layer']), ('costmap_cell_not_known_low_cost', layer))
                set_cell(grids[layer], target, 0)
        grids['global'].info.origin.position.x = 0.
        path, facts = node.dispatch.live_path(goal, node.dispatch.fresh())
        self.assertIsNone(path)
        self.assertIsNone(facts['start_body_exclusion']['blocked_start_cell']['costmap_cells']['global'])

    def test_legacy_dispatch_and_wrong_ack_block_send(self):
        node = self.node()
        node.t = 25.
        node.send_goal('tb1', (-1.3, 0.), 1)
        self.assertEqual(node.legacy, [('tb1', (-1.3, 0.), 1)])
        self.assertFalse(node.wire)
        node.update_pose(55., 550)
        node.legacy_missing = True
        with self.assertRaises(SafetyAdmissionError):
            node.reserve()
        self.assertFalse(node.sends)
        self.assertFalse(node.events_of(dispatch.DEDICATED[dispatch.REQUEST]))

    def test_same_uuid_real_lifecycle_and_resource_release(self):
        node = self.node()
        node.reserve()
        request, uuid, _ = node.sends[0]
        self.assertIsInstance(request, FollowPath.Goal)
        self.assertEqual(request.path.header.frame_id, 'map')
        self.assertEqual(request.goal_checker_id, 'goal_checker')
        self.assertGreater(len(request.path.poses), 30)
        self.assertAlmostEqual(request.path.poses[-1].pose.position.x, 1.30)
        self.assertTrue(all(p.header == request.path.header for p in request.path.poses))
        handle, result = node.accept()
        handle.status = GoalStatus.STATUS_EXECUTING
        node.update_pose(55.1, 551, tb1=(-.55, .08))
        node.dispatch.monitor()
        node.t = 56.
        result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        self.assertEqual([kind for kind, _ in node.wire], ['request', 'response', 'result'])
        self.assertEqual({key for _, key in node.wire}, {bytes(uuid.uuid).hex()})
        reqs, replies, terms, errors = _dispatch_records(node.rows, dispatch.base.ROBOTS)
        self.assertEqual((list(reqs.values()), list(replies.values()), list(terms.values()), errors),
                         ([1], [True], [4], []))
        bind, = node.events_of('exp03_resource_bind')
        self.assertEqual((bind['action'], bind['uuid']), ('/tb1/follow_path', bytes(uuid.uuid).hex()))
        for i in range(1, 4):
            node.update_pose(56. + i/10, 560 + i, tb1=(1.1, .11))
            node.dispatch.monitor()
        self.assertNotIn('intersection', node.dispatch.leases)

    def test_tracking_waits_for_executing_then_cancels_same_uuid(self):
        for stale in (False, True):
            with self.subTest(stale=stale):
                node = self.node()
                node.reserve()
                handle, _ = node.accept()
                node.update_pose(55.1, 551, tb1=(-.55, .34 if not stale else .08))
                node.dispatch.monitor()
                self.assertFalse(node.cancels)
                handle.status = GoalStatus.STATUS_EXECUTING
                node.dispatch.monitor()
                if stale:
                    node.t = 55.4
                    node.dispatch.monitor()
                    self.assertFalse(node.cancels)
                    node.t = 56.
                    node.dispatch.monitor()
                event, = node.events_of('exp03_follow_path_tracking_cancel_requested')
                self.assertEqual(event['reason'], 'tracking_input_stale' if stale else 'tracking_center_outside_tube')
                self.assertEqual(node.cancels, [bytes(handle.goal_id.uuid).hex()])
                self.assertIn('intersection', node.dispatch.leases)


if __name__ == '__main__':
    unittest.main()
