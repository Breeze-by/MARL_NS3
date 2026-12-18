from dataclasses import replace
import json
import math
from pathlib import Path
import unittest

from multi_robot_exploration.allocation import KEEP, WAIT, JointAction, frozen

from .exploration_segments import (BOUNDS, CENTER, CLEARANCE_M, FRAME, GOAL_TOLERANCE_M,
                                   PARK_OFFSET_M, RESOURCE, ClearedDoor, DoorLease, Ownership, Parked,
                                   admit, admit_final, capture_intents)


X, Y = CENTER
ARCHIVE = Path(__file__).resolve().parents[2] / 'local-runs/e02/s04r07/controller/allocation-events.jsonl'


def snapshot(route):
    robots = (dict(id='tb1', state='idle', pose=(*route[0], 0.), task_token=3),
              dict(id='tb2', state='active', task_token=7), dict(id='tb3', state='idle', task_token=0))
    observation = frozen(dict(decision_id=4, map_version=18, sim_stamp=40., trigger=None, robots=robots,
                              candidates=(dict(robot='tb1', frame=FRAME, position=route[-1]),),
                              action_mask=((True,), (False,), (False,)),
                              joint_assignment_rule='maximum-participation-v1'))
    return observation, JointAction(4, 18, (0, KEEP, WAIT))


class ExplorationSegmentsTest(unittest.TestCase):
    def setUp(self):
        self.route = ((X - .4, Y - 1.6), (X, Y - .3), (X, Y + .3), (X - .8, Y + 1.8))
        self.observation, self.action = snapshot(self.route)
        self.intent, self.keep, self.wait = capture_intents(self.observation, self.action, (self.route,))
        self.owner = Ownership(self.intent, 4)
        self.poses = dict(tb1=(*self.route[0], 1., 40.), tb2=(X-1.8, Y-1.8, 0., 40.),
                          tb3=(X+1.8, Y+1.8, 0., 40.))
        self.context = dict(owner=self.owner, prior_motion_fenced=True, now_g=40., poses=self.poses, lease=None)

    def parked_context(self):
        return dict(self.context, now_g=45., parked=Parked(self.owner, 44.9),
                    poses=dict(tb1=(X, Y-PARK_OFFSET_M, math.pi/2, 45.),
                               tb2=(*self.poses['tb2'][:3], 45.), tb3=(*self.poses['tb3'][:3], 45.)))

    def test_preserves_original_intent_and_certifies_only_exact_pre_door_path(self):
        sent_to_checker = []

        def certify(segment):
            sent_to_checker.append(segment)
            return True

        result = admit(self.intent, **self.context, certify=certify)
        segment = result.segment
        self.assertEqual(result.disposition, 'pre_door')
        self.assertEqual(sent_to_checker, [segment])
        self.assertEqual((segment.frame, segment.resource), (FRAME, RESOURCE))
        self.assertEqual(segment.waypoints, (self.poses['tb1'][:3], (X, Y-PARK_OFFSET_M, math.pi/2)))
        self.assertGreater(BOUNDS[1] - segment.waypoints[-1][1], CLEARANCE_M + GOAL_TOLERANCE_M)
        self.assertEqual((segment.owner, segment.lease), (self.owner, None))
        self.assertEqual((self.intent.target, self.intent.route), (self.route[-1], self.route))
        self.assertEqual(self.action.choices, (0, KEEP, WAIT))
        self.assertEqual(self.observation['action_mask'], ((True,), (False,), (False,)))
        self.assertEqual((admit(self.keep).disposition, admit(self.wait).disposition), ('KEEP', 'WAIT'))

    def test_one_bend_recertifies_only_blocked_pre_door_within_budget(self):
        for enabled, passes_on, count in ((False, 2, 1), (True, 1, 1), (True, 2, 2), (True, 3, 3)):
            attempts = []

            def check(segment):
                attempts.append(segment)
                return len(attempts) == passes_on

            result = admit(self.intent, **self.context, certify=check, one_bend=enabled)
            self.assertEqual(len(attempts), count)
            self.assertEqual(result.segment, attempts[-1] if enabled else None)
            start, end = attempts[0].waypoints
            for segment in attempts[1:]:
                a, mid, b = segment.waypoints
                self.assertEqual((a, b, segment.owner), (start, end, self.owner))
                self.assertAlmostEqual(math.dist(mid[:2], [(a[i]+b[i])/2 for i in (0, 1)]), .05)
                self.assertLess(mid[1], BOUNDS[1] - CLEARANCE_M)
        poses = dict(self.poses, tb1=(X, Y-PARK_OFFSET_M-1.499, 0., 40.))
        attempts = []
        result = admit(self.intent, **dict(self.context, poses=poses), certify=attempts.append, one_bend=True)
        self.assertEqual((len(attempts), result.reason), (1, 'strict_corridor_unverified'))

    def test_requires_same_parked_frontier_token_and_door_lease(self):
        parked = self.parked_context()
        self.assertEqual(admit(self.intent, **parked, certify=lambda _: True).reason, 'lease_required')
        lease = DoorLease(self.owner, 'H1.1-001')
        held = dict(parked, lease=lease)
        result = admit(self.intent, **held, certify=lambda _: True)
        self.assertEqual(result.disposition, 'crossing')
        self.assertEqual(result.segment.waypoints, (parked['poses']['tb1'][:3], (*CENTER, math.pi/2),
                                                    (X, Y+PARK_OFFSET_M, math.pi/2)))
        self.assertGreater(result.segment.waypoints[-1][1] - BOUNDS[3], CLEARANCE_M + GOAL_TOLERANCE_M)
        self.assertEqual((result.segment.owner.token, result.segment.lease), (4, lease))
        foreign = Ownership(replace(self.intent, decision_id=5), 4)
        for override, reason in ((dict(lease=DoorLease(foreign, 'H1.1-002')), 'resource_held_by_other_owner'),
                                 (dict(parked=Parked(foreign, 44.9)), 'park_confirmation_mismatch'),
                                 (dict(parked=None), 'park_confirmation_required'),
                                 (dict(owner=Ownership(self.intent, 5)), 'original_frontier_ownership_missing')):
            with self.subTest(reason=reason):
                outcome = admit(self.intent, **dict(held, **override), certify=lambda _: True)
                self.assertEqual((outcome.disposition, outcome.reason, outcome.segment), ('WAIT', reason, None))

    def test_unknown_costmap_prior_motion_and_occupancy_hold(self):
        parked = self.parked_context()
        scenarios = (
            (dict(parked, certify=lambda _: None), 'strict_corridor_unverified'),
            (dict(parked, certify=lambda _: False), 'strict_corridor_unverified'),
            (parked, 'strict_corridor_unverified'),
            (dict(parked, prior_motion_fenced=False), 'prior_motion_unresolved'),
            (dict(parked, poses=dict(parked['poses'], tb2=(X, Y, 0., 44.7))),
             'current_common_poses_unavailable'),
            (dict(parked, poses=dict(parked['poses'], tb2=(X, Y, 0., 45.))), 'nonowner_resource_occupancy'),
            (dict(parked, poses=dict(parked['poses'], tb1=(X, Y, 0., 45.))), 'start_outside_clear_approach_side'),
        )
        for context, reason in scenarios:
            with self.subTest(reason=reason):
                outcome = admit(self.intent, **context)
                self.assertEqual((outcome.disposition, outcome.reason, outcome.segment), ('WAIT', reason, None))
        without_lease_state = {key: value for key, value in parked.items() if key != 'lease'}
        self.assertEqual(admit(self.intent, **without_lease_state).reason, 'resource_lease_unknown')

    def test_complete_polyline_detects_detour_and_rejects_truncation(self):
        start, target = (X-.3, Y-1.5), (X+.3, Y-1.5)
        detour = (start, (X, Y+1.), target)
        observation, action = snapshot(detour)
        for route, classification, reason in (
                (detour, 'touches', 'ambiguous_resource_passage'),
                ((start, target), 'clear', 'outside_motion_unverified'),
                (detour[:-1], 'unknown', 'local_route_unavailable'),
                (None, 'unknown', 'local_route_unavailable')):
            with self.subTest(classification=classification):
                intent, *_ = capture_intents(observation, action, (route,))
                self.assertEqual(intent.route_class, classification)
                self.assertEqual(admit(intent).reason, reason)
        with self.assertRaisesRegex(ValueError, 'one snapshot'):
            capture_intents(observation, replace(action, map_version=19), (detour,))
        with self.assertRaisesRegex(ValueError, 'joint mask'):
            capture_intents(observation, replace(action, choices=(WAIT, KEEP, WAIT)), (detour,))

    def test_reverse_passage_requires_clear_far_endpoint(self):
        route = ((X, Y+1.5), (X, Y+.6), (X, Y-.6))
        intent, *_ = capture_intents(*snapshot(route), (route,))
        self.assertEqual((intent.route_class, intent.direction), ('crossing', -1))
        context = dict(self.context, owner=Ownership(intent, 4),
                       poses=dict(self.poses, tb1=(*route[0], 0., 40.)))
        self.assertEqual(admit(intent, **context).reason, 'frontier_before_certified_exit')
        route = (*route[:-1], (X, Y-1.2))
        intent, *_ = capture_intents(*snapshot(route), (route,))
        context['owner'] = Ownership(intent, 4)
        result = admit(intent, **context, certify=lambda _: True)
        self.assertEqual(result.segment.waypoints[-1], (X, Y+PARK_OFFSET_M, -math.pi/2))

    def test_final_leg_can_leave_exit_pocket_but_cannot_reenter(self):
        from .exploration_fence import (Command, FollowPathPermission, PlatformBound, Pose, Velocity,
                                        allows_command)

        lease = DoorLease(self.owner, 'H1.1-001')
        cleared = ClearedDoor(lease, 51.9)
        poses = {r: (*p[:3], 52.) for r, p in self.poses.items()}
        start = X, Y+PARK_OFFSET_M, math.pi/2
        poses['tb1'] = (*start, 52.)
        target = (*self.intent.target, math.pi/2)
        ctx = dict(now_g=52., poses=poses, lease=None, prior_motion_fenced=True, certify=lambda _: True)
        allowed = admit_final(self.owner, cleared, waypoints=(start, target), **ctx)
        self.assertEqual(allowed.disposition, 'final')
        self.assertEqual(allowed.segment.waypoints[-1][:2], self.intent.target)
        self.assertEqual(admit_final(self.owner, cleared, waypoints=(start, (*CENTER, 0.), target), **ctx).reason,
                         'final_path_would_reenter_door')
        vel = Velocity(52.04, .1, 0.)
        fence = dict(robot='tb1', now_g=52.04, pose=Pose('tb1', FRAME, 52., *start[:2]),
                     measured=vel, command=Command('smoother', vel, 'final-uuid'),
                     bound=PlatformBound('synthetic', .30, .05, .26, 1., .1),
                     current_follow_path_uuid='final-uuid', current_owner=self.owner,
                     current_lease=None, permission=FollowPathPermission('final-uuid', allowed.segment, 52., 52.1))
        self.assertTrue(allows_command(**fence))
        self.assertFalse(allows_command(**dict(fence, current_lease=lease)))

    @unittest.skipUnless(ARCHIVE.is_file(), 'Local s04r07 archive unavailable')
    def test_s04r07_intent_without_captured_f0_route_waits(self):
        pending = {35.: 'tb2', 40.: 'tb1'}
        with ARCHIVE.open() as events:
            for line in events:
                if '"kind": "traditional_real_decision"' not in line:
                    continue
                row = json.loads(line)
                robot = pending.pop(row['sim'], None)
                if robot is None:
                    continue
                obs = frozen(row['observed_state_and_candidates'])
                action = JointAction(obs['decision_id'], obs['map_version'], row['choices'])
                routes = (None,) * len(obs['candidates'])
                intent = next(item for item in capture_intents(obs, action, routes) if item.robot == robot)
                self.assertEqual(intent.target, obs['candidates'][intent.choice]['position'])
                self.assertLess(obs['robots'][int(robot[-1])-1]['pose'][1], BOUNDS[1])
                self.assertGreater(intent.target[1], BOUNDS[3])
                self.assertEqual(admit(intent).reason, 'local_route_unavailable')
                if not pending:
                    break
        self.assertFalse(pending)


if __name__ == '__main__':
    unittest.main()
