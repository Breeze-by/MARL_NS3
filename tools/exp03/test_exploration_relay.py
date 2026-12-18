from copy import deepcopy
from collections import deque
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

from . import exploration_relay
from .exploration_fence import Command, Pose, Velocity, allows_command
from .exploration_relay import (
    ActionSource, DriverSample, DriverWatch, DriveState, FRAME, NS, PERMIT_VERSION, RESOURCE, VERSION, ZERO,
    axes, decode_permit, guardian_allows, inside, load_profile, metadata_executor, pose_samples, private_topic,
    publisher_match, remember_sample, straight_slot,
)
from .exploration_segments import CENTER


UUID = 'abcdef00000000000000000000000001'
OTHER = 'abcdef00000000000000000000000002'
BOUND = dict(binding='test fixture', body_radius_m=.31, stop_travel_m=.08,
             max_linear_mps=.29, max_angular_radps=1.1, max_sample_age_s=.25)
OWNER = dict(robot='tb1', token=7, direction=1)


def wire():
    x, y = CENTER
    return dict(version=PERMIT_VERSION, session_id='fixture', robot='tb1', seq=3, issued_g=10.,
                expires_g=10.4, owner=OWNER.copy(), lease=dict(lease_id='7', owner=OWNER.copy()),
                follow_path=dict(uuid=UUID, accepted_g=9.9, segment=dict(
                    phase='crossing', frame=FRAME, resource=RESOURCE, pose_g=9.7,
                    checked_g=9.8, tube_radius_m=.12, waypoints=[[x, y - .8, 0.], [x, y + .8, 0.]])))


def straight_profile():
    starts = dict(tb1=25., tb2=35., tb3=45.)
    return dict(version=VERSION, mode='calibration', bound=BOUND | {'stop_travel_m': .20},
                assay_bounds=list(exploration_relay.STIMULUS_BOUNDS),
                stops=[dict(id=robot, robot=robot, earliest_g=g + .6, latest_g=g + 4., trigger_mps=.23)
                       for robot, g in starts.items()],
                stimulus=dict(version=exploration_relay.STIMULUS_VERSION, speed_mps=.26, starts_g=starts))


class RelayTest(unittest.TestCase):
    def test_straight_stimulus_refresh_fits_wall_watchdog_at_quarter_rtf(self):
        clock_tick_g = .01
        refresh_wall_s = (exploration_relay.STIMULUS_PERIOD_G + clock_tick_g) / .25
        self.assertLess(refresh_wall_s + exploration_relay.PERIOD_S, exploration_relay.SAMPLE_WALL_S)

    def test_straight_stimulus_is_sealed_to_calibration_lanes_and_slots(self):
        profile = straight_profile()
        _, _, stops, stimulus = load_profile(profile, [20, 140])
        self.assertFalse(straight_slot(stimulus, stops, 'tb1', 24.99))
        self.assertTrue(straight_slot(stimulus, stops, 'tb1', 25.))
        self.assertFalse(straight_slot(stimulus, stops, 'tb1', 29.))
        self.assertFalse(straight_slot(stimulus, stops, 'tb2', 25.))
        for update in ({'mode': 'exploration', 'bound': BOUND},
                       {'assay_bounds': [-1.15, -5.425, 2.65, -2.8]},
                       {'stimulus': profile['stimulus'] | {'speed_mps': .30}},
                       {'stimulus': profile['stimulus'] | {'starts_g': {'tb1': 25.}}},
                       {'stops': [profile['stops'][0] | {'latest_g': 29.1}, *profile['stops'][1:]]}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                load_profile(profile | update, [20, 140])

    def test_straight_stimulus_waits_for_real_zero_and_latches_after_steady_driver(self):
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float64MultiArray

        outputs = []

        class OfflineNode:
            def __init__(self, _):
                pass

            def create_subscription(self, *_):
                pass

            def create_publisher(self, _, topic, __):
                return SimpleNamespace(publish=lambda msg: outputs.append((topic, msg)))

            def create_timer(self, *_, **__):
                pass

            def destroy_node(self):
                pass

        def spin():
            relay = executor.node
            state = relay.states['tb1']
            state.graph = True
            gateway = dict(direct_reference=True, connected=True, failure=None,
                           guards={'1': dict(armed=True, fault=None, reason=None)})
            control = dict(mode='RUN', failure=None, expected_shutdown=False, authority_exited=False)

            def clock(g):
                wall = time.time_ns()
                relay.now_g, relay.clock_progress = g, time.monotonic()
                relay.clocks.append((wall, g))
                relay.authority = dict(gateway=(wall, gateway), control=(wall, control))

            def drive(g, seq, target):
                data = [g, float(seq), g - .001, target, 0., *([0.] * 8), 1.]
                relay.on_drive('tb1', Float64MultiArray(data=data), dict(source_timestamp=time.time_ns()))

            def samples(robot, wall):
                g = relay.now_g - .005
                pose = Pose(robot, FRAME, g, 0., -4.5)
                return ((pose, Velocity(g, .259, 0.), .259, 0.), (g, wall, Time(sec=25))), None

            relay.live_samples = samples
            relay.check_graph = lambda _: None
            clock(24.99)
            drive(24.99, 10, 0.)
            relay.stimulate('tb1')
            self.assertEqual(outputs, [])

            clock(25.)
            relay.states['tb2'].action.follow = {UUID: 2}
            relay.stimulate('tb1')
            self.assertEqual(outputs[-1][1].linear.x, 0.)
            clock(25.06)
            drive(25.06, 11, 0.)
            relay.stimulate('tb1')
            self.assertTrue(all(getattr(command.linear, 'x') == 0. for _, command in outputs))

            relay.states['tb2'].action.follow.clear()
            clock(25.12)
            relay.stimulate('tb1')
            self.assertEqual(outputs[-1][1].linear.x, .26)
            nav = Twist()
            nav.linear.x = .20
            before = len(outputs)
            relay.on_command('tb1', 'smoother', nav, {})
            self.assertEqual(len(outputs), before)
            for index in range(1, 16):
                g = 25.12 + .034 * index
                clock(g)
                drive(g, 11 + index, .26)
                relay.calibration_stop('tb1')
                relay.stimulate('tb1')
            self.assertTrue(state.stopped)
            self.assertEqual(outputs[-1][1].linear.x, 0.)
            self.assertTrue(all(topic == '/tb1/cmd_vel' for topic, _ in outputs))

        executor = SimpleNamespace(spin=spin, shutdown=lambda: None)
        executor.add_node = lambda node: setattr(executor, 'node', node)
        with TemporaryDirectory() as case:
            profile = straight_profile()
            with (patch('rclpy.node.Node', OfflineNode), patch('rclpy.init'), patch('rclpy.shutdown'),
                  patch.object(exploration_relay, 'load_case', return_value=(Path(case), 102, *load_profile(profile, [20, 140]), False, None)),
                  patch.object(exploration_relay, 'metadata_executor', return_value=executor)):
                exploration_relay.main()
            rows = list(map(json.loads, (Path(case) / exploration_relay.EVENTS).read_text().splitlines()))
        self.assertEqual(rows[0]['stimulus'], profile['stimulus'])
        stop, = (row for row in rows if row['kind'] == 'trial_stop')
        self.assertEqual(stop['reason'], 'measured_speed')
        self.assertEqual(stop['command_source'], 'straight_assay')
        self.assertEqual(stop['command'], [.26, 0.])
        self.assertGreaterEqual(stop['g'], 25.6)

    def test_driver_heartbeat_with_frozen_sequence_never_proves_consumption(self):
        watch = DriverWatch()
        wall = 10 * NS
        self.assertFalse(watch.retry_zero(10.))
        watch.observe(DriverSample(24.96, 3006, 24.95, ZERO, wall - 100_000_000))
        watch.observe(DriverSample(25., 3007, 24.99, ZERO, wall))
        self.assertFalse(watch.ready(25., wall))
        self.assertTrue(watch.start_zero(25., 10.))
        self.assertFalse(watch.start_zero(25.01, 10.01))
        self.assertFalse(watch.retry_zero(10.249))
        self.assertTrue(watch.retry_zero(10.25))
        watch.observe(DriverSample(25.10, 3007, 24.99, ZERO, wall + 250_000_000))
        self.assertFalse(watch.zero_acked)
        self.assertFalse(watch.ready(25.10, wall + 250_000_000))
        watch.observe(DriverSample(25.14, 3008, 25.13, ZERO, wall + 300_000_000))
        self.assertFalse(watch.ready(25.12, wall + 310_000_000))
        self.assertFalse(watch.start_zero(25.12, 10.32, probe=True))
        self.assertTrue(watch.ready(25.14, wall + 310_000_000))
        self.assertFalse(watch.retry_zero(11.))
        self.assertFalse(watch.ready(25.14, wall + 810_000_000))

    def test_driver_stall_after_motion_needs_a_new_consumed_zero(self):
        watch = DriverWatch()
        wall = 10 * NS
        watch.observe(DriverSample(24.96, 2651, 24.95, ZERO, wall - 100_000_000))
        watch.observe(DriverSample(25., 2652, 24.99, ZERO, wall))
        watch.begin_motion(25., wall)
        self.assertTrue(watch.motion_live(25.01, wall + 10_000_000))
        self.assertFalse(watch.motion_consumed(25.01, wall + 10_000_000))
        watch.observe(DriverSample(25.05, 2653, 25.03, (.26, 0.), wall + 120_000_000))
        self.assertTrue(watch.motion_consumed(25.05, wall + 120_000_000))
        watch.observe(DriverSample(25.29, 2653, 25.03, (.26, 0.), wall + 650_000_000))
        self.assertFalse(watch.motion_live(25.29, wall + 650_000_000))
        self.assertTrue(watch.start_zero(25.29, 10.65, force=True))
        self.assertTrue(watch.retry_zero(10.91))
        self.assertTrue(watch.stop_overdue(25.42, 11.16))
        watch.observe(DriverSample(25.45, 2654, 25.43, ZERO, wall + 1_200_000_000))
        self.assertFalse(watch.stop_overdue(25.45, 11.20))
        self.assertFalse(watch.retry_zero(11.30))

    def test_calibration_steady_forward_checks_driver_samples_and_consumed_target(self):
        watch = DriverWatch()
        wall = 10 * NS
        watch.observe(DriverSample(25., 10, 25., ZERO, wall))
        watch.begin_motion(25., wall)
        for index in range(1, 15):
            g = 25. + .034 * index
            watch.observe(DriverSample(g, 10 + index, g, (.26, .05), wall + 100_000_000 * index))
        self.assertTrue(watch.steady_forward(25.48))
        self.assertFalse(watch.steady_forward(25.56))
        watch.observe(DriverSample(25.51, 25, 25.50, ZERO, wall + 1_500_000_000))
        self.assertFalse(watch.steady_forward(25.51))
        for target in ((.22, .05), (.26, .11)):
            with self.subTest(target=target):
                watch.samples.pop()
                watch.samples.append(DriverSample(25.51, 25, 25.50, target, wall + 1_500_000_000))
                self.assertFalse(watch.steady_forward(25.51))
        data = [25.6, 26., 25.58, .26, 0., *([0.] * 8), 1.]
        self.assertEqual(DriverSample.decode(data, wall).seq, 26)
        data[1] = 26.1
        self.assertIsNone(DriverSample.decode(data, wall))

    def test_future_pose_and_correction_keep_previous_fresh_source(self):
        state = DriveState()
        wall = 10 * NS
        remember_sample(state.odom, 24.970, wall - 30_000_000, 'previous')
        remember_sample(state.odom, 25.006, wall - 1_000_000, 'next tick')
        remember_sample(state.corrections, 24.800, wall - 40_000_000, 25.000)
        remember_sample(state.corrections, 25.003, wall - 2_000_000, 25.203)
        project = lambda g, message, header: (g, message, header)
        self.assertEqual(pose_samples(state.odom, state.corrections, 25., wall, .12, project),
                         (((24.970, 'previous', 25.000), state.corrections[0]), None))
        self.assertEqual(pose_samples(state.odom, state.corrections, 25.010, wall, .12, project),
                         (((25.006, 'next tick', 25.203), state.corrections[1]), None))
        self.assertFalse(remember_sample(state.odom, 24.980, wall, 'reordered'))
        self.assertEqual([row[2] for row in state.odom], ['previous', 'next tick'])

    def test_c07_held_correction_replays_at_older_header_and_separate_ages(self):
        wall = 10 * NS
        odom = deque([(26.622, wall - 130_000_000, 'observed odom')])
        held = 26.400, wall - 1_200_000_000, 26.600
        future = 26.651, wall - 10_000_000, 26.851
        corrections = deque([held, future])
        project = lambda g, message, header: (g, message, header)
        args = (odom, corrections, 26.650, wall, .12, project)
        self.assertEqual(pose_samples(*args), (((26.622, 'observed odom', 26.600), held), None))
        self.assertEqual(pose_samples(odom, corrections, None, *args[3:]), (None, 'clock_unavailable'))
        self.assertEqual(pose_samples(odom, corrections, 26.650, wall + 121_000_000, .12, project),
                         (None, 'odom_window'))
        self.assertEqual(pose_samples(odom, corrections, 26.650, wall + 51_000_000, .12, project),
                         (None, 'tf_window'))
        self.assertEqual(pose_samples(odom, [held], 26.651, wall, .12, project), (None, 'tf_window'))
        self.assertEqual(pose_samples([(26.520, wall, 'stale G')], *args[1:]), (None, 'odom_window'))
        self.assertEqual(pose_samples(odom, [], *args[2:]), (None, 'tf_window'))
        self.assertEqual(pose_samples(*args[:-1], lambda *_: None), (None, 'tf_lookup'))
        self.assertEqual(pose_samples(odom, [future], *args[2:]), (None, 'tf_window'))

    def test_humble_projection_and_static_receipt_without_ros_init(self):
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy
        from tf2_msgs.msg import TFMessage

        class OfflineNode:
            def __init__(self, _):
                self.subs = {}

            def create_subscription(self, _, topic, callback, qos):
                self.subs[topic] = callback, qos

            def create_publisher(self, *_):
                return SimpleNamespace(publish=lambda _: None)

            def create_timer(self, *_, **__):
                pass

            def destroy_node(self):
                pass

        def transform(parent, child, nsec=0, x=0.):
            message = TransformStamped()
            message.header.frame_id = parent
            message.child_frame_id = child
            message.header.stamp.sec = 25 if parent == 'map' else 0
            message.header.stamp.nanosec = nsec
            message.transform.rotation.w = 1.
            message.transform.translation.x = x
            return message

        def spin():
            relay = executor.node
            receive, qos = relay.subs['/tb1/tf_static']
            self.assertEqual(qos.depth, 64)
            self.assertEqual(qos.durability, DurabilityPolicy.TRANSIENT_LOCAL)
            info = dict(source_timestamp=101, received_timestamp=102)
            receive(TFMessage(transforms=[transform('base_footprint', 'base_link')]), info)
            receive_tf, _ = relay.subs['/tb1/tf']
            first_tf_at = time.time_ns() - 800_000_000
            for nsec in (0, 200_000_000):
                receive_tf(TFMessage(transforms=[transform('map', 'odom', nsec)]),
                           dict(source_timestamp=first_tf_at + nsec))
            receive_tf(TFMessage(transforms=[transform('map', 'odom', 200_000_000)]),
                       dict(source_timestamp=time.time_ns()))
            self.assertEqual(relay.states['tb1'].corrections[-1][1], first_tf_at + 200_000_000)
            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.header.stamp.sec, odom.header.stamp.nanosec = 25, 224_000_000
            odom.pose.pose.orientation.w = 1.
            correction = transform('map', 'odom', 200_000_000).header.stamp
            self.assertIsNone(relay.project_pose('tb1', 25.224, odom, correction))
            relay.decision('tb1', 'tf_lookup')
            receive(TFMessage(transforms=[transform(FRAME, 'map', x=-.31)]), info)
            pose, _, _, _ = relay.project_pose('tb1', 25.224, odom, correction)
            self.assertIs(type(pose.x), float)
            self.assertEqual((pose.x, pose.y), (-.31, 0.))
            self.assertEqual(pose.stamp_g, 25.224)

        executor = SimpleNamespace(spin=spin, shutdown=lambda: None)
        executor.add_node = lambda node: setattr(executor, 'node', node)
        with TemporaryDirectory() as case:
            bound, assay, stops, stimulus = load_profile(dict(version=VERSION, mode='exploration', bound=BOUND), [20, 140])
            with (patch('rclpy.node.Node', OfflineNode), patch('rclpy.init'), patch('rclpy.shutdown'),
                  patch.object(exploration_relay, 'load_case', return_value=(Path(case), 102, bound, assay, stops, stimulus, False, None)),
                  patch.object(exploration_relay, 'metadata_executor', return_value=executor)):
                exploration_relay.main()
            rows = list(map(json.loads, (Path(case) / exploration_relay.EVENTS).read_text().splitlines()))
        static = [row for row in rows if row['kind'] == 'tf_static_receipt']
        self.assertEqual([row['edges'][0]['parent'] for row in static], ['base_footprint', FRAME])
        self.assertEqual(static[1]['dds_source_ns'], 101)
        self.assertEqual(static[1]['dds_received_ns'], 102)
        lookup = next(row for row in rows if row.get('reason') == 'tf_lookup')
        self.assertFalse(lookup['static_map_seen'])
        self.assertIn(lookup['tf_issue']['exception'], ('LookupException', 'ConnectivityException'))
        self.assertEqual(lookup['tf_issue']['pose_g'], 25.224)
        self.assertEqual(lookup['tf_issue']['correction_header_g'], 25.2)

    def test_frozen_behavior_publishers_resolve_incrementally(self):
        behavior = '/tb1/behavior_server'
        unresolved = '/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_'
        expected = [behavior] * 4
        for count in range(4):
            with self.subTest(count=count):
                self.assertEqual(publisher_match([behavior] * count, expected), (False, False))
                self.assertEqual(publisher_match([behavior] * count + [unresolved] * (4 - count), expected),
                                 (False, False))
        self.assertEqual(publisher_match(expected, expected), (True, False))
        self.assertEqual(publisher_match(expected + [behavior], expected), (False, True))
        self.assertEqual(publisher_match([behavior, '/tb1/unexpected'], expected), (False, True))
        for node in ('velocity_smoother', 'controller_server', 'bt_navigator'):
            endpoint = [f'/tb1/{node}']
            self.assertEqual(publisher_match(endpoint, endpoint), (True, False))
            self.assertEqual(publisher_match(endpoint * 2, endpoint), (False, True))

    def test_latched_fault_records_one_drive_reason_per_robot(self):
        import os
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String

        def test_executor():
            executor = metadata_executor()

            def spin():
                relay, = executor.get_nodes()
                relay.fault('first')
                relay.fault('second')
                relay.on_fault(String(data='{"session_id": 102}'), {})
                relay.on_command('tb1', 'smoother', Twist(), {})
                relay.stop('tb1', 'unverified_command_time')
            executor.spin = spin
            return executor

        with TemporaryDirectory() as case:
            bound, assay, stops, stimulus = load_profile(dict(version=VERSION, mode='exploration', bound=BOUND), [20, 140])
            with (patch.dict(os.environ, ROS_DOMAIN_ID='183'),
                  patch.object(exploration_relay, 'load_case', return_value=(Path(case), 102, bound, assay, stops, stimulus, False, None)),
                  patch.object(exploration_relay, 'metadata_executor', side_effect=test_executor)):
                exploration_relay.main()
            rows = list(map(json.loads, (Path(case) / exploration_relay.EVENTS).read_text().splitlines()))
        self.assertEqual([r['reason'] for r in rows if r['kind'] == 'relay_fault'], ['first'])
        self.assertEqual([(r['robot'], r['reason']) for r in rows if r['kind'] == 'drive'],
                         [('tb1', 'first'), ('tb2', 'first'), ('tb3', 'first')])

    def test_wire_permit_binds_exact_predicate_inputs(self):
        bound, _, _, _ = load_profile(dict(version=VERSION, mode='exploration', bound=BOUND), [20, 140])
        p = decode_permit(wire(), 'tb1')
        v = Velocity(9.99, .15, .2)
        args = dict(robot='tb1', now_g=10., pose=Pose('tb1', FRAME, 9.99, *CENTER), measured=v,
                    command=Command('smoother', v, UUID), bound=bound, current_owner=p.owner,
                    current_lease=p.lease, current_follow_path_uuid=UUID, permission=p.follow)
        self.assertTrue(allows_command(**args))
        self.assertFalse(allows_command(**(args | dict(current_lease=None))))
        self.assertFalse(allows_command(**(args | dict(command=Command('behavior', v, UUID)))))

    def test_nav_lease_requires_opt_in_matching_status_and_unrevoked_owner(self):
        owner = OWNER | dict(direction=0)
        row = wire() | dict(nav_uuid=UUID, follow_path=None, owner=owner, lease=dict(owner=owner, lease_id='7'))
        with self.assertRaises(ValueError):
            decode_permit(row, 'tb1')
        for update in (dict(owner=None), dict(lease=None), dict(owner=OWNER),
                       dict(nav_uuid='0'*32), dict(follow_path=wire()['follow_path'])):
            with self.subTest(update=update), self.assertRaises(ValueError):
                decode_permit(row | update, 'tb1', nav_lease=True)
        state = DriveState()
        state.received_permit(row, 'tb1', 10, nav_lease=True)
        state.received_permit(row | dict(seq=4, issued_g=10.1), 'tb1', 20, nav_lease=True)
        self.assertEqual(state.nav_since, 10)
        gate = state.action
        gate.status('navigate', {UUID: 2}, 11)
        self.assertFalse(gate.admits('smoother', 11, 11, .25, state.permit[0]))
        self.assertTrue(gate.admits('smoother', 21, 21, .25, state.permit[0]))
        for actions in ({OTHER: 2}, {UUID: 3}, {UUID: 2, OTHER: 2}):
            gate.status('navigate', actions, gate.nav_at + 1)
            self.assertFalse(gate.admits('smoother', 22, 22, .25, state.permit[0]))
        gate.status('navigate', {UUID: 2}, 24)
        state.received_permit(row | dict(seq=5, nav_uuid=None), 'tb1', 25, nav_lease=True)
        state.received_permit(row, 'tb1', 26, nav_lease=True)
        self.assertFalse(gate.admits('smoother', 27, 27, .25, state.permit[0]))
        state.received_permit(row | dict(seq=6), 'tb1', 28, nav_lease=True)
        self.assertEqual(state.nav_since, 28)

    def test_local_transit_requires_prior_ordinary_drive_and_live_clearance(self):
        state = DriveState()
        row = wire() | dict(owner=None, follow_path=None, lease=None)
        state.received_permit(row, 'tb1', 12, nav_lease=True)
        state.action.status('navigate', {UUID: 2}, 13)
        state.action.status('follow', {OTHER: 2}, 14)
        x, y = CENTER
        # The south pocket extends 1.05 m below the doorway center.
        pose = Pose('tb1', FRAME, 10.9, x, y - 1.05 - .43 - .12 - .05)
        def margin(source='smoother', p=pose, g=11., window=(10., 16., 5.)):
            return state.local_clearance(source, p, g, .43, window)
        self.assertIsNone(margin())
        state.ordinary_uuid = UUID
        self.assertAlmostEqual(margin(), .02)
        self.assertIsNone(margin('behavior'))
        self.assertIsNone(margin(p=replace(pose, y=pose.y+.025)))
        self.assertIsNone(margin(g=15., p=replace(pose, stamp_g=15.)))
        self.assertIsNone(margin(window=(10., 11., 5.)))
        state.action.status('navigate', {OTHER: 2}, 15)
        self.assertIsNone(margin())
        state.action.status('navigate', {UUID: 2}, 16)
        state.action.status('follow', {}, 17)
        self.assertIsNone(margin())
        state.action.status('follow', {OTHER: 2}, 18)
        state.received_permit(wire() | dict(seq=4, follow_path=None), 'tb1', 19, nav_lease=True)
        self.assertIsNone(state.ordinary_uuid)
        self.assertIsNone(margin())

    def test_bad_permits_and_replays_do_not_authorize(self):
        for update in ({'expires_g': 11.}, {'owner': None}, {'lease': None}, {'seq': True}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                decode_permit(wire() | update, 'tb1')
        bad = deepcopy(wire())
        bad['follow_path']['segment']['waypoints'][0][0] = float('nan')
        with self.assertRaises(ValueError):
            decode_permit(bad, 'tb1')
        row = wire()
        state = DriveState()
        state.received_permit(row, 'tb1', 20)
        state.received_permit(row | dict(seq=2), 'tb1', 30)
        state.received_permit(row, 'tb1', 40)
        self.assertEqual(state.permit[1], 20)

    def test_typed_child_requires_drained_epoch_feedback_raw_and_source_order(self):
        p = decode_permit(wire(), 'tb1')
        gate = ActionSource()
        t = 4 * NS
        gate.raw((.1, 0.), t - 150_000_000, t)
        gate.smoother((0., 0.), t - 130_000_000)
        gate.status('follow', {UUID: 2}, t - 120_000_000)
        allowed = lambda s='smoother', at=t, wall=t: gate.admits(s, at, wall, .25, p)
        self.assertFalse(allowed())
        gate.feedback.append(t - 90_000_000)
        gate.raw((.1, 0.), t - 100_000_000, t)
        self.assertFalse(allowed())
        gate.raw((.1, 0.), t - 80_000_000, t)
        self.assertTrue(allowed())
        self.assertFalse(allowed('behavior'))
        self.assertFalse(allowed(at=t - 81_000_000))
        self.assertFalse(allowed(wall=t + 200_000_000))
        gate.status('navigate', {OTHER: 2}, t + 1)
        self.assertFalse(allowed())
        gate.status('follow', {}, t + 2)
        self.assertFalse(allowed())

    def test_old_smoother_output_cannot_open_replacement_uuid(self):
        gate = ActionSource()
        p = decode_permit(wire(), 'tb1')
        gate.raw((.1, 0.), 10, 10)
        gate.status('follow', {UUID: 2}, 20)
        self.assertFalse(gate.drained)
        gate.feedback.append(21)
        gate.raw((.1, 0.), 22, 22)
        self.assertFalse(gate.admits('smoother', 23, 23, .25, p))
        gate.smoother((0., 0.), 24)
        gate.status('follow', {UUID: 3}, 25)
        self.assertFalse(gate.admits('smoother', 26, 26, .25, p))
        gate.status('follow', {}, 27)
        gate.status('follow', {OTHER: 2}, 28)
        gate.feedback.append(29)
        gate.raw((.1, 0.), 30, 30)
        self.assertFalse(gate.admits('smoother', 31, 31, .25, p))
        replacement = replace(p, follow=replace(p.follow, uuid=OTHER))
        self.assertTrue(gate.admits('smoother', 31, 31, .25, replacement))
        self.assertFalse(gate.smoother((0., 0.), 23))

    def test_ordinary_tree_is_disjoint_from_owned_pending_or_direct(self):
        p = decode_permit(wire() | dict(owner=None, lease=None, follow_path=None), 'tb1')
        gate = ActionSource()
        gate.status('follow', {UUID: 2}, 1)
        self.assertFalse(gate.admits('smoother', 5, 5, .25, p))
        gate.status('navigate', {OTHER: 2}, 2)
        self.assertTrue(gate.admits('smoother', 5, 5, .25, p))
        self.assertTrue(gate.admits('behavior', 5, 5, .25, p))
        self.assertFalse(gate.admits('smoother', 5, 5, .25, replace(p, owner=decode_permit(wire(), 'tb1').owner)))
        self.assertEqual(private_topic('tb1', 'smoother'), '/tb1/exp03/h11/smoother_cmd_vel')
        self.assertEqual(private_topic('tb1', 'behavior'), '/tb1/exp03/h11/behavior_cmd_vel')

    def test_axes_and_a0_fail_closed(self):
        vector = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)
        command = SimpleNamespace(linear=vector(-.15, .02, 0.), angular=vector(0., 0., .1))
        self.assertIsNone(axes(command))
        self.assertAlmostEqual(axes(command, measured=True)[0], (.15**2 + .02**2)**.5)
        command.linear.y = 0.
        self.assertEqual(axes(command), (-.15, .1))
        command.linear.x = float('nan')
        self.assertIsNone(axes(command, measured=True))
        g = dict(connected=True, direct_reference=True, failure=None,
                 guards={'1': dict(armed=True, fault=None, reason=None)})
        c = dict(mode='RUN', failure=None, expected_shutdown=False, authority_exited=False)
        self.assertTrue(guardian_allows(g, c, 'tb1'))
        self.assertFalse(guardian_allows(g, c, 'tb2'))
        self.assertFalse(guardian_allows(g, c | {'mode': 'HOLD'}, 'tb1'))
        self.assertFalse(guardian_allows(g, c | {'authority_exited': True}, 'tb1'))

    def test_calibration_isolated_assay_and_hard_deadline(self):
        profile = dict(version=VERSION, mode='calibration', bound=BOUND | dict(stop_travel_m=.20),
                       assay_bounds=[-1.14, -5.425, 2.65, -2.80],
                       stops=[dict(id='tb1-stop', robot='tb1', earliest_g=26., latest_g=33., trigger_mps=.23)])
        bound, assay, stops, stimulus = load_profile(profile, [20, 140])
        self.assertIsNone(stimulus)
        radius = bound.body_radius_m + bound.stop_travel_m
        self.assertTrue(inside(assay, Pose('tb1', FRAME, 26., -.48, -4.6), radius))
        self.assertFalse(inside(assay, Pose('tb1', FRAME, 26., -.48, -2.87), radius))
        stop = stops['tb1']
        self.assertIsNone(stop.reason(25.99, .24, True))
        self.assertIsNone(stop.reason(26., .24, False))
        self.assertEqual(stop.reason(26.1, -.24, True), 'measured_speed')
        self.assertEqual(stop.reason(33., None, False), 'deadline')
        self.assertEqual(stop.reason(33.1, .24, True), 'deadline')
        with self.assertRaises(ValueError):
            load_profile(profile | {'assay_bounds': [-1., -5., 2., -1.]}, [20, 140])
        with self.assertRaises(ValueError):
            load_profile(profile | {'stops': profile['stops'] * 2}, [20, 140])

    def test_humble_preserves_actual_dds_source_timestamp(self):
        import os
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String

        # Isolated DDS domain, no simulator, action server, drive topic or A0 endpoint.
        rclpy.init(args=[], domain_id=183)
        node = Node('exp03_h11_metadata_test')
        executor = metadata_executor()
        executor.add_node(node)
        try:
            topic = f'/exp03_h11_metadata_test_{os.getpid()}'
            messages = []
            node.create_subscription(String, topic, lambda msg, info: messages.append((msg.data, info)), 1)
            publisher = node.create_publisher(String, topic, 1)
            start = time.time_ns()
            deadline = time.monotonic() + 2.
            while not messages and time.monotonic() < deadline:
                publisher.publish(String(data='source witness'))
                executor.spin_once(timeout_sec=.04)
            self.assertTrue(messages)
            value, info = messages[0]
            self.assertEqual(value, 'source witness')
            self.assertLessEqual(start, info['source_timestamp'])
            self.assertLessEqual(info['source_timestamp'], time.time_ns())
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
