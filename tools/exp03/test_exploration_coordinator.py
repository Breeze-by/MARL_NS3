from concurrent.futures import Future
from contextlib import nullcontext
from functools import partial
import json
import math
from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from multi_robot_exploration.allocation import Allocator, JointAction, WAIT, frozen

from .exploration_children import ChildKey
from .exploration_coordinator import PERMIT_PERIOD_WALL_S, PERMIT_VERSION, PEER_TIME, ExplorationCoordinator, install
from .exploration_fence import Command, PlatformBound, Pose, Velocity, allows_command
from .exploration_relay import decode_permit
from .exploration_segments import CENTER, FRAME, PARK_OFFSET_M, TRACKING_TUBE_M
from .resource_leasing import ROBOTS
from .test_exploration_children import Handle, Safety


X, Y = CENTER
START = (X, Y - 1.4, math.pi / 2)
PARK = (X, Y - PARK_OFFSET_M, math.pi / 2)
EXIT = (X, Y + PARK_OFFSET_M, math.pi / 2)
FAR = (X + 3., Y + 2., 0.)
TARGET = (X + .1, Y + 1.6)
CROSS = (START[:2], CENTER, TARGET)


class ExplorationCoordinatorTest(unittest.TestCase):
    def setUp(self):
        self.clock = 40.
        self.journal, self.native_sends, self.child_sends, self.snapshots = [], [], [], []
        self.safety = Safety([])
        self.allocator = Allocator(emit=self.journal.append, task_timeout_s=60.)
        self.allocator.map = {}
        self.policy_views = []
        self.plan = dict(tb1=(TARGET, CROSS))
        self.node = SimpleNamespace(allocator=self.allocator, now=lambda: self.clock, lock=RLock(),
                                    goal_handles={}, peer_keepout_state=None, shared_navigation_map_active=True,
                                    policy=SimpleNamespace(select=self.select), joint_participation=True, arm='rl',
                                    ledger=SimpleNamespace(call=lambda _: nullcontext(), add=lambda _: None),
                                    config=dict(episode_decisions=99), decisions=0, pose_tf_errors={},
                                    record=self.journal.append, halt=self.allocator.stop,
                                    dispatch_requested_cancels=lambda: None,
                                    send_goal=lambda *args: self.native_sends.append(args))
        self.startup = SimpleNamespace(contract=dict(first_decision_ns=25_000_000_000,
                                                    decision_permission_end_ns=140_000_000_000), failure=None)
        self.certificates = set(('pre_door', 'crossing', 'final'))
        self.server_ready = True
        self.coordinator = ExplorationCoordinator(
            self.node, self.startup, self.safety, PlatformBound('test', .34, .03, .26, 1.5, .25),
            publish=lambda data: self.snapshots.append(json.loads(json.dumps(data, allow_nan=False))),
            prepare_send=self.prepare_send, send=self.send, peer_fresh=lambda row, _: row['ready'],
            certify=self.certify, observe=self.observe)
        self.poses(40.)

    def poses(self, now, tb1=START, tb2=FAR, tb3=(X - 3., Y - 2., 0.), *, moving=False, peer_now=None):
        self.clock = now
        for robot, pose in zip(ROBOTS, (tb1, tb2, tb3), strict=True):
            self.allocator.update_robot(robot, pose, now, (.15, 0., 0.) if moving and robot == 'tb1' else (0., 0., 0.))
        self.node.peer_keepout_state = dict(
            generated_sim=now, time_contract=PEER_TIME, odom_receipt_clock_basis='ros-sim-v1', ready=True,
            odom_stamps=dict.fromkeys(ROBOTS, now if peer_now is None else peer_now),
            poses={r: s.pose[:2] for r, s in self.allocator.robots.items()})

    def observe(self, allocator):
        allocator.decision_id += 1
        robots, candidates, routes, masks = [], [], [], []
        for robot, state in allocator.robots.items():
            robots.append(dict(id=robot, state=state.state, task_token=state.token, pose=state.pose))
            if state.state == 'idle' and robot in self.plan:
                target, route = self.plan[robot]
                candidates.append(dict(robot=robot, frame=FRAME, position=target))
                routes.append(route)
        for robot in ROBOTS:
            masks.append(tuple(c['robot'] == robot for c in candidates))
        return frozen(dict(decision_id=allocator.decision_id, map_version=allocator.map_version,
                           sim_stamp=self.clock, trigger=None, robots=robots, candidates=candidates,
                           action_mask=masks, halted=None)), tuple(routes)

    def select(self, observation):
        self.policy_views.append(observation)
        choices = tuple(next((i for i, legal in enumerate(mask) if legal), WAIT if robot['state'] == 'idle' else -1)
                        for robot, mask in zip(observation['robots'], observation['action_mask'], strict=True))
        return JointAction(observation['decision_id'], observation['map_version'], choices)

    def certify(self, node, segment, poses):
        self.assertEqual(poses[segment.owner.intent.robot][3], segment.pose_g)
        self.assertAlmostEqual(segment.tube_radius_m, TRACKING_TUBE_M + .04)
        return (SimpleNamespace(local_path=segment.waypoints) if segment.phase in self.certificates else None,
                dict(test_gate=segment.phase))

    def prepare_send(self, key, certificate):
        self.assertFalse(any(r['request_uuid'] == key.uuid for _, r in self.safety.calls))
        return certificate.local_path if self.server_ready else None

    def send(self, key, payload):
        segment = self.coordinator.parent.segment
        self.assertEqual(payload, segment.waypoints)
        self.assertEqual(self.safety.calls[-1][1]['request_uuid'], key.uuid)
        self.assertEqual(self.safety.calls[-1][0], 'request')
        future = Future()
        self.child_sends.append((key, segment, future))
        return future

    def step(self, now, pose, **kwargs):
        self.poses(now, pose, **kwargs)
        self.pulse()

    def pulse(self):
        self.coordinator.tick()
        self.coordinator.heartbeat()

    def snapshot(self, robot='tb1'):
        return next(row for row in reversed(self.snapshots) if row['robot'] == robot)

    def accept(self):
        key, segment, future = self.child_sends[-1]
        self.assertIsNone(self.snapshot(key.robot)['follow_path'])
        handle = Handle(key.uuid)
        future.set_result(handle)
        return key, segment, handle

    def start_crossing(self):
        result = self.coordinator.allocate_common()
        self.assertEqual(result['proposals'], {'tb1': (TARGET, 1)})
        self.assertFalse(self.native_sends)
        self.pulse()
        pre_key, pre, pre_handle = self.accept()
        self.assertEqual((pre.phase, pre_key.token), ('pre_door', 1))
        self.step(40.1, START, moving=True)
        self.assertEqual(self.snapshot()['follow_path']['uuid'], pre_key.uuid)
        self.step(40.2, PARK)
        pre_handle.result.set_result(SimpleNamespace(status=4))
        self.assertIsNone(self.snapshot()['follow_path'])
        self.coordinator.tick()  # Result timestamp itself is insufficient.
        for stamp in (40.3, 40.4):
            self.step(stamp, PARK)
            self.assertEqual(len(self.child_sends), 1)
        self.step(40.5, PARK)
        self.assertEqual(len(self.child_sends), 2)
        self.assertEqual(self.allocator.history, [])
        cross_key, cross, cross_handle = self.accept()
        self.assertEqual((cross.phase, cross_key.token), ('crossing', 1))
        self.assertEqual(cross.lease, self.coordinator.lease)
        self.step(40.6, (*CENTER, math.pi / 2), moving=True)
        return pre_key, cross_key, cross_handle

    def test_exact_parent_park_cross_handoff_final_and_permit(self):
        pre, cross, handle = self.start_crossing()
        snap = self.snapshot()
        self.assertEqual((snap['version'], snap['session_id'], snap['issued_g']), (PERMIT_VERSION, 17, 40.6))
        self.assertGreater(snap['expires_g'], snap['issued_g'])
        self.assertEqual(snap['owner'], dict(robot='tb1', token=1, direction=1))
        self.assertEqual(snap['lease']['owner'], snap['owner'])
        permit = decode_permit(snap, 'tb1')
        self.assertEqual(permit.follow.uuid, cross.uuid)
        self.assertEqual(permit.follow.segment.tube_radius_m, TRACKING_TUBE_M)
        for robot in ('tb2', 'tb3'):
            other = decode_permit(self.snapshot(robot), robot)
            self.assertEqual((other.seq, other.lease), (permit.seq, permit.lease))
            self.assertIsNone(other.owner)
            self.assertIsNone(other.follow)
        velocity = Velocity(40.6, .1, 0.)
        self.assertTrue(allows_command(robot='tb1', now_g=40.6, pose=Pose('tb1', FRAME, 40.6, X, Y),
                                       measured=velocity, command=Command('smoother', velocity, cross.uuid),
                                       bound=self.coordinator.bound, current_follow_path_uuid=cross.uuid,
                                       current_owner=permit.owner, current_lease=permit.lease,
                                       permission=permit.follow))
        self.assertEqual(self.allocator.robots['tb1'].state, 'pending')
        self.step(40.7, EXIT)
        handle.result.set_result(SimpleNamespace(status=4))
        self.step(40.8, EXIT)
        self.coordinator.tick()  # Duplicate source samples must not count.
        self.step(40.9, EXIT, peer_now=40.8)
        self.assertIsNotNone(self.coordinator.lease)
        self.step(41., EXIT)
        self.assertIsNotNone(self.coordinator.lease)
        self.step(41.1, EXIT)
        final, segment, handle = self.accept()
        self.assertEqual((final.token, segment.phase, segment.waypoints[-1][:2]), (1, 'final', TARGET))
        self.assertIsNone(segment.lease)
        self.assertEqual(len({pre.uuid, cross.uuid, final.uuid}), 3)
        self.assertEqual(self.allocator.robots['tb1'].uuid, final.uuid)
        self.assertFalse(self.allocator.visited)
        self.step(41.2, EXIT)
        handle.result.set_result(SimpleNamespace(status=4))
        self.step(41.3, (*TARGET, 0.))
        self.assertEqual(self.allocator.visited, [TARGET])
        self.assertEqual([r['uuid'] for r in self.allocator.history], [final.uuid])
        self.assertIsNone(self.coordinator.parent)
        requests = [r for r in self.journal if r['kind'] == 'exp03_exploration_child_sending']
        self.assertEqual([r['request_uuid'] for r in requests], [pre.uuid, cross.uuid, final.uuid])

    def test_missing_route_far_prewarms_but_near_defer_keeps_original_f0_action(self):
        self.node.shared_navigation_map_active = False
        self.node.peer_keepout_state = None
        alternatives = (X - 3., Y - 3.)
        self.plan = dict(tb1=(TARGET, None), tb2=(alternatives, None), tb3=((X - 4., Y - 2.), None))
        # Keep tb2's intended ordinary route entirely outside H1.1.
        self.allocator.update_robot('tb2', (X - 3., Y + 2., 0.), self.clock, (0., 0., 0.))
        result = self.coordinator.allocate_common()
        self.assertEqual(result['action'].choices, (0, 1, 2))
        self.assertEqual(set(result['proposals']), {'tb2', 'tb3'})
        self.assertEqual(self.allocator.robots['tb1'].token, 0)
        self.assertEqual(self.policy_views[0]['action_mask'][0], (True, False, False))
        self.assertEqual(self.native_sends, [('tb2', alternatives, 1), ('tb3', (X - 4., Y - 2.), 1)])
        self.assertFalse(self.child_sends)
        trace = next(r for r in self.journal if r['kind'] == 'rl_joint_action')
        self.assertEqual(trace['dispatch_choices'], (WAIT, 1, 2))

    def test_pocket_conflict_stages_confirmed_cross_but_never_invents_crossing(self):
        self.poses(40., PARK)
        self.plan['tb1'] = (TARGET, (PARK[:2], CENTER, TARGET))
        self.coordinator.allocate_common()
        self.assertIsNotNone(self.coordinator.parent)
        for stamp in (40.1, 40.2, 40.3):
            self.step(stamp, PARK)
        self.assertEqual(self.child_sends[0][1].phase, 'crossing')
        self.assertFalse(self.native_sends)
        same_side = (X+.1, Y-1.8)
        # This route crosses the parking pocket only. The original F0 target is
        # on the same side of the door and must not become a generated crossing.
        self.plan['tb2'] = (same_side, ((X + 2., Y - .8), PARK[:2], same_side))
        self.poses(40.4, PARK, tb2=(X + 2., Y - .8, 0.))
        result = self.coordinator.allocate_common()
        self.assertEqual(result['action'].choices, (-1, 0, WAIT))
        self.assertEqual(result['proposals'], {})
        self.assertEqual(self.allocator.robots['tb2'].token, 0)

    def test_cancellation_while_occupied_does_not_handoff_before_result_or_clear(self):
        _, cross, handle = self.start_crossing()
        self.coordinator.pause('test_pause')
        self.assertIsNone(self.snapshot()['follow_path'])
        self.assertEqual(handle.cancel_calls, 1)
        self.step(40.7, EXIT)  # Pose clearance before the result does not count.
        self.assertEqual(self.coordinator.children.current('tb1'), cross)
        self.poses(40.8, (*CENTER, 0.))
        handle.result.set_result(SimpleNamespace(status=5))
        for stamp in (40.9, 41.0, 41.1):
            self.step(stamp, (*CENTER, 0.))
            self.assertIsNotNone(self.coordinator.lease)
        self.step(41.2, EXIT)
        self.step(41.6, EXIT)  # This gap restarts the clearance samples.
        self.step(41.7, EXIT)
        self.assertIsNotNone(self.coordinator.lease)
        self.step(41.8, EXIT)
        self.assertIsNone(self.coordinator.lease)
        self.assertIsNone(self.coordinator.parent)
        self.assertEqual(len(self.child_sends), 2)
        self.assertEqual(self.allocator.history[-1]['status'], 'canceled')
        self.assertFalse(self.allocator.visited)

    def test_unresolved_pose_removes_permit_and_cancels_only_owned_uuid(self):
        _, cross, handle = self.start_crossing()
        self.step(40.7, (*CENTER, 0.), peer_now=40.)
        self.assertIsNone(self.snapshot()['follow_path'])
        self.assertEqual(handle.cancel_calls, 0)
        self.step(41.3, (*CENTER, 0.), peer_now=40.)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(self.coordinator.children.current('tb1'), cross)
        self.assertIsNotNone(self.snapshot()['lease'])

    def test_motionless_live_uuid_cancels_without_releasing_door(self):
        _, cross, handle = self.start_crossing()
        for frame in range(407, 508):
            self.step(frame / 10, (*CENTER, math.pi / 2))
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(self.coordinator.children.current('tb1'), cross)
        self.assertIsNotNone(self.coordinator.lease)
        self.assertIsNone(self.snapshot()['follow_path'])
        pause = next(r for r in self.journal if r['kind'] == 'exp03_h11_pause')
        self.assertEqual(pause['reason'], 'no_measured_path_progress')

    def test_invalid_certificate_fails_before_parent_reservation(self):
        self.certificates.remove('pre_door')
        result = self.coordinator.allocate_common()
        self.assertFalse(result['proposals'])
        self.assertEqual(self.allocator.robots['tb1'].token, 0)
        self.assertIsNone(self.coordinator.parent)
        self.assertFalse(self.safety.calls)

    def test_real_humble_pose_scalars_are_normalized_for_ordinary_dispatch(self):
        from geometry_msgs.msg import PointStamped, TransformStamped
        from tf2_geometry_msgs import do_transform_point

        point, tf = PointStamped(), TransformStamped()
        point.point.x, point.point.y = FAR[:2]
        tf.transform.rotation.w = 1.
        projected = do_transform_point(point, tf).point
        self.assertIs(type(projected.x), np.float64)
        state = self.allocator.robots['tb1']
        state.pose = (projected.x, projected.y, np.float32(0.))
        state.velocity = (np.float64(0.), 0., 0.)
        native = self.coordinator._native('tb1', self.clock)
        self.assertTrue(all(type(x) is float for vector in native for x in vector))
        for invalid in (True, np.bool_(True), np.float64(np.inf), '0'):
            with self.subTest(invalid=invalid):
                state.pose = (projected.x, projected.y, invalid)
                self.assertIsNone(self.coordinator._native('tb1', self.clock))
        state.pose = (projected.x, projected.y, 0.)
        target = (FAR[0] + .5, FAR[1])
        self.plan['tb1'] = (target, None)
        self.coordinator.allocate_common()
        self.assertEqual(self.native_sends, [('tb1', target, 1)])

    def test_wall_heartbeat_requires_advancing_sim_window_under_hq_lock(self):
        publish = self.coordinator.publish

        def locked_publish(data):
            self.assertTrue(self.node.lock._is_owned())
            publish(data)

        self.coordinator.publish = locked_publish
        for stamp, expected in ((24.99, 0), (25., 1), (25., 1), (25.02, 2), (140., 2)):
            self.clock = stamp
            self.coordinator.heartbeat()  # Independent of the simulation monitor callback.
            self.assertEqual(self.coordinator.sequence, expected)
        self.assertEqual(self.snapshot()['issued_g'], 25.02)

    def test_preflight_not_ready_holds_staged_parent_without_crossing_lease(self):
        self.coordinator.allocate_common()
        self.pulse()
        _, _, handle = self.accept()
        self.step(40.2, PARK)
        handle.result.set_result(SimpleNamespace(status=4))
        self.server_ready = False
        for stamp in (40.3, 40.4, 40.5, 40.6):
            self.step(stamp, PARK)
        self.assertEqual(len(self.child_sends), 1)
        self.assertIsNone(self.coordinator.lease)
        self.assertIsNone(self.coordinator.children.current('tb1'))
        self.assertEqual([kind for kind, _ in self.safety.calls], ['request', 'response', 'result'])
        self.server_ready = True
        self.step(40.7, PARK)
        self.assertEqual(len(self.child_sends), 2)
        self.assertIsNotNone(self.coordinator.lease)

    def test_pose_age_at_nanosecond_boundary(self):
        self.coordinator.bound = PlatformBound('test', .31, .12, .26, 1.1, .12)
        self.assertTrue(self.coordinator._fresh(119.88, 120.00000000000001))
        self.assertFalse(self.coordinator._fresh(119.879999999, 120.))
        self.assertFalse(self.coordinator._fresh(120.000000001, 120.))

    def install_nav_lease(self, **settings):
        from multi_robot_exploration.control import HeadquartersControl

        node = self.node
        self.startup.next_slot = 45_000_000_000
        node.robot_nav_clients = {r: SimpleNamespace(server_is_ready=lambda: self.server_ready) for r in ROBOTS}
        node.goal_response_callback = partial(HeadquartersControl.goal_response_callback, node)
        node.goal_result_callback = partial(HeadquartersControl.goal_result_callback, node)
        node.request_uuids = {}
        node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        node.create_timer = lambda *args, **kwargs: None
        node.create_publisher = lambda *_: SimpleNamespace(publish=lambda msg: self.snapshots.append(json.loads(msg.data)))
        with patch('peer_keepout.state_fresh', return_value=True):
            self.coordinator = install(node, self.startup, safety=self.safety,
                                       config=dict(bound=self.coordinator.bound, execution='nav_lease', **settings))
        self.coordinator.observe = self.observe

    def test_fresh_dispatch_waits_for_post_decision_inputs_and_original_goal(self):
        self.install_nav_lease(fresh_dispatch=True, pocket_exit='same_robot_once')
        self.poses(40., peer_now=39.7)
        self.assertEqual(self.node.allocate_common()['proposals'], {'tb1': (TARGET, 1)})
        self.assertEqual(self.coordinator.parent.phase, 'await_fresh')
        self.assertIsNone(self.snapshot()['lease'])
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.step(40.1, START, peer_now=40.)
        self.step(40.2, START, tb2=EXIT)
        self.step(40.3, START, moving=True)
        self.step(40.4, (*CENTER, 0.))
        self.server_ready = False
        self.step(40.5, START)
        self.server_ready = True
        self.allocator.local_goal_valid = lambda *_: False
        self.step(40.6, START)
        self.assertFalse(self.native_sends)
        self.allocator.local_goal_valid = lambda *_: True
        self.step(40.7, START)
        self.step(40.8, START)
        self.assertEqual(self.native_sends, [('tb1', TARGET, 1)])
        self.assertEqual(len(self.policy_views), 1)
        self.assertEqual(self.snapshot()['lease']['owner']['token'], 1)
        self.assertIsNone(self.snapshot()['nav_uuid'])
        dispatch, = [e for e in self.journal if e['kind'] == 'exp03_h11_fresh_dispatch']
        self.assertAlmostEqual(dispatch['delay_sim_s'], .7)
        self.assertFalse(any(e['kind']=='exp03_h11_lease_continued' for e in self.journal))

    def test_fresh_dispatch_expires_before_next_decision_and_on_cancel(self):
        for reason in ('next_decision', 'canceled', 'halted', 'changed_token'):
            with self.subTest(reason=reason):
                self.setUp()
                self.install_nav_lease(fresh_dispatch=True)
                target = (X+1.4, Y-1.55)
                self.plan['tb1'] = (target, (START[:2], PARK[:2], target))
                self.poses(40., peer_now=39.7)
                self.node.allocate_common()
                self.assertEqual(self.coordinator.parent.phase, 'await_fresh')
                state = self.allocator.robots['tb1']
                if reason == 'next_decision':
                    self.poses(45.)
                    self.plan.clear()
                    self.node.allocate_common()
                    self.assertEqual(self.policy_views[-1]['robots'][0]['state'], 'idle')
                else:
                    if reason == 'canceled':
                        state.cancel_requested = True
                    elif reason == 'halted':
                        self.node.halt('stop')
                    else:
                        state.token += 1
                    self.step(40.1, START)
                self.assertIsNone(self.coordinator.parent)
                self.assertFalse(self.native_sends)
                self.assertIsNone(self.snapshot()['lease'])

    def test_fresh_dispatch_never_reserves_an_ineligible_target_or_unknown_route(self):
        self.install_nav_lease(fresh_dispatch=True)
        self.poses(40., peer_now=39.7)
        for target, route in ((EXIT[:2], (START[:2], CENTER, EXIT[:2])), (TARGET, None)):
            self.plan['tb1'] = (target, route)
            self.assertEqual(self.node.allocate_common()['proposals'], {})
            self.assertIsNone(self.coordinator.parent)
        self.assertFalse(self.native_sends)

    def nav_request(self, *, accepted=True, **settings):
        self.install_nav_lease(**settings)
        self.node.allocate_common()
        self.assertEqual(self.native_sends, [('tb1', self.plan['tb1'][0], 1)])
        self.assertIsNotNone(self.snapshot()['lease'])
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.node.request_uuids['tb1', 1] = uuid = 'ab' * 16
        handle = Handle(uuid, accepted=accepted)
        future = Future()
        future.set_result(handle)
        self.node.goal_response_callback('tb1', 1, future)
        self.step(40.1, START)
        self.assertEqual(decode_permit(self.snapshot(), 'tb1', nav_lease=True).nav_uuid,
                         uuid if accepted else None)
        self.assertIsNone(self.snapshot('tb2')['nav_uuid'])
        self.assertIsNone(self.snapshot()['follow_path'])
        return handle

    def test_nav_lease_uuid_terminal_and_exit(self):
        handle = self.nav_request()
        self.step(40.2, (*CENTER, 1.57), moving=True)
        self.step(40.3, EXIT)
        handle.result.set_result(SimpleNamespace(status=4))
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.assertEqual(self.allocator.visited, [TARGET])
        for t in (40.4, 40.5, 40.6):
            self.assertIsNotNone(self.coordinator.lease)
            self.step(t, (*TARGET, 1.57))
        self.assertIsNone(self.coordinator.lease)
        release, = [r for r in self.journal if r['kind'] == 'exp03_h11_lease_released']
        self.assertEqual((release['crossed'], release['uuid'], release['raw_status'], release['entry_g']),
                         (True, 'ab'*16, 4, 40.2))

    def test_nav_lease_revokes_and_holds_on_cancel_while_occupied(self):
        handle = self.nav_request()
        self.step(40.2, START, peer_now=39.8)
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.step(40.3, START, tb2=EXIT)
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.step(40.4, PARK)
        self.assertIsNotNone(self.snapshot()['nav_uuid'])
        self.allocator.robots['tb1'].cancel_requested = True
        self.step(40.5, PARK)
        self.assertIsNone(self.snapshot()['nav_uuid'])
        handle.result.set_result(SimpleNamespace(status=5))
        for t in (40.6, 40.7, 40.8):
            self.step(t, PARK)
        self.assertIsNotNone(self.coordinator.lease)
        self.assertFalse(self.coordinator.parent.clear)
        self.node.halt('window_end')
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.assertIsNotNone(self.snapshot()['lease'])

    def test_nav_lease_pocket_only_and_rejected(self):
        target = (X+1.4, Y-1.55)
        self.plan['tb1'] = (target, (START[:2], PARK[:2], target))
        self.nav_request(accepted=False)
        self.assertEqual(self.snapshot()['owner']['direction'], 0)
        self.assertEqual(self.allocator.history[-1]['status'], 'rejected')
        for t in (40.2, 40.3, 40.4):
            self.step(t, (*target, 0.))
        self.assertIsNone(self.coordinator.lease)
        release, = [r for r in self.journal if r['kind'] == 'exp03_h11_lease_released']
        self.assertFalse(release['crossed'])

    def test_pocket_exit_atomic_single_successor(self):
        # At START the body has 1 cm clearance, the stopping envelope overlaps by 2 cm.
        handle = self.nav_request(pocket_exit='same_robot_once')
        original = self.snapshot()['lease']['lease_id']
        handle.result.set_result(SimpleNamespace(status=5))
        target = (X+1.8, Y-1.7)
        self.plan['tb1'] = (target, (START[:2], target))
        for t in (40.2, 40.3):
            self.step(t, START)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.step(40.4, START)
        self.assertEqual(self.node.allocate_common()['proposals'], {'tb1': (target, 2)})
        continuation, = [r for r in self.journal if r['kind'] == 'exp03_h11_lease_continued']
        self.assertEqual((continuation['lease_id'], continuation['uuid'], continuation['raw_status']),
                         (original, 'ab'*16, 5))
        self.assertFalse(continuation['released_to_idle'])
        self.assertEqual(len(continuation['pocket_samples']), 3)
        self.assertTrue(all(row['lease'] for row in self.snapshots))
        self.assertIsNone(self.snapshot()['nav_uuid'])
        self.assertEqual(self.snapshot()['lease']['lease_id'], continuation['successor_lease_id'])
        self.assertEqual(self.snapshot()['owner']['token'], 2)
        self.node.request_uuids['tb1', 2] = uuid = 'bc'*16
        successor = Handle(uuid)
        future = Future()
        future.set_result(successor)
        self.node.goal_response_callback('tb1', 2, future)
        self.step(40.5, START)
        self.assertEqual(self.snapshot()['nav_uuid'], uuid)
        successor.result.set_result(SimpleNamespace(status=6))
        self.plan['tb1'] = (TARGET, CROSS)
        for t in (40.6, 40.7, 40.8):
            self.step(t, START)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.assertFalse(any(r['kind']=='exp03_h11_lease_released' for r in self.journal))
        for t in (40.9, 41., 41.1):
            self.step(t, (*target, 0.))
        release, = [r for r in self.journal if r['kind']=='exp03_h11_lease_released']
        self.assertEqual(release['uuid'], uuid)
        self.assertIsNone(self.coordinator.lease)

    def test_pocket_exit_retains_on_body_occupancy_or_unchanged_target(self):
        handle = self.nav_request(pocket_exit='same_robot_once')
        handle.result.set_result(SimpleNamespace(status=6))
        for t in (40.2, 40.3, 40.4):
            self.step(t, START)
        self.assertEqual(self.node.allocate_common()['proposals'], {})  # Same F0 goal.
        target = (X+.6, Y+1.9)
        self.plan['tb1'] = (target, None)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.plan['tb1'] = (target, (START[:2], CENTER, target))
        for t in (40.5, 40.6, 40.7):
            self.step(t, PARK)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.step(40.8, START)
        self.step(40.9, START)
        self.step(41., START, tb2=EXIT)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        for t in (41.1, 41.2, 41.3):
            self.step(t, START)
        self.assertEqual(self.node.allocate_common()['proposals'], {'tb1': (target, 2)})

    def test_pocket_exit_disabled_by_default_and_never_after_success(self):
        for settings, status in (({}, 5), ({'pocket_exit': 'same_robot_once'}, 4)):
            with self.subTest(status=status):
                self.setUp()
                handle = self.nav_request(**settings)
                handle.result.set_result(SimpleNamespace(status=status))
                target = (X+1.8, Y-1.7)
                self.plan['tb1'] = (target, (START[:2], target))
                for t in (40.2, 40.3, 40.4):
                    self.step(t, START)
                self.assertEqual(self.node.allocate_common()['proposals'], {})
                self.assertEqual(self.snapshot()['owner']['token'], 1)

    def test_nav_lease_requires_stationary_start_and_unprotected_target(self):
        self.install_nav_lease()
        self.poses(40., moving=True)
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.poses(45.)
        self.plan['tb1'] = (EXIT[:2], (START[:2], CENTER, EXIT[:2]))
        self.assertEqual(self.node.allocate_common()['proposals'], {})
        self.assertIsNone(self.coordinator.lease)
        self.assertFalse(self.native_sends)

    def test_install_uses_steady_clock_and_builds_real_goal_before_send(self):
        from rclpy.clock import ClockType
        from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
        from rclpy.time import Time

        self.node.create_publisher = lambda *_: SimpleNamespace(publish=lambda _: None)
        self.node.subscriptions_kept = []
        self.node.create_subscription = lambda msg, topic, callback, qos: (topic, qos)
        timers, sent = [], []
        self.node.create_timer = lambda period, callback, **kwargs: timers.append((period, callback, kwargs))
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=40.))
        client = SimpleNamespace(server_is_ready=lambda: self.server_ready,
                                 send_goal_async=lambda goal, goal_uuid: sent.append((goal, goal_uuid)))
        with patch('rclpy.action.ActionClient', return_value=client):
            coordinator = install(self.node, self.startup, safety=self.safety,
                                  config={'bound': self.coordinator.bound, 'approach': 'one_bend'})
        self.assertTrue(coordinator.one_bend)
        self.assertCountEqual([topic for topic, _ in self.node.subscriptions_kept],
                              [f'/{robot}/{layer}_costmap/costmap'
                               for robot in ROBOTS for layer in ('local', 'global')])
        for _, qos in self.node.subscriptions_kept:
            self.assertEqual((qos.depth, qos.durability, qos.reliability),
                             (1, DurabilityPolicy.TRANSIENT_LOCAL, ReliabilityPolicy.RELIABLE))
        period, callback, kwargs = timers[1]
        self.assertEqual((period, callback, kwargs['clock'].clock_type),
                         (PERMIT_PERIOD_WALL_S, coordinator.heartbeat, ClockType.STEADY_TIME))
        key = ChildKey(0, 'tb1', 1, 'ab' * 16)
        cert = SimpleNamespace(local_path=(START, PARK))
        self.server_ready = False
        self.assertIsNone(coordinator.prepare_send(key, cert))
        self.server_ready = True
        goal, uuid = coordinator.prepare_send(key, cert)
        self.assertEqual((goal.controller_id, goal.path.header.frame_id, bytes(uuid.uuid).hex()),
                         ('FollowPath', 'map', key.uuid))
        self.assertFalse(sent)
