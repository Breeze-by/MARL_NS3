from dataclasses import replace
import math
import unittest

from .exploration_fence import Command, FollowPathPermission, PlatformBound, Pose, Velocity, allows_command
from .exploration_segments import (
    CENTER, FRAME, GOAL_TOLERANCE_M, PARK_OFFSET_M, TRACKING_TUBE_M, DoorLease, Intent, Ownership, Parked, admit,
)


X, Y = CENTER
NOW = 10.0
UUID = 'abcdef00000000000000000000000001'


class ExplorationFenceTest(unittest.TestCase):
    def setUp(self):
        # Synthetic limits exercise geometry. They bind no real platform.
        self.bound = PlatformBound('synthetic', .30, .08, .25, .9, .20)
        self.motion = Velocity(9.95, .20, .5)
        self.context = dict(robot='tb1', now_g=NOW, pose=Pose('tb1', FRAME, 9.96, X, Y - 1.6),
                            measured=self.motion, command=Command('smoother', self.motion), bound=self.bound)

    def allowed(self, **updates):
        return allows_command(**(self.context | updates))

    def owned(self, phase, direction=1):
        start = (X, Y - direction * (1.6 if phase == 'pre_door' else PARK_OFFSET_M))
        target = (X, Y + direction * 1.6)
        intent = Intent('tb1', 8, 21, 8.0, 6, 0, target, (start, target), 'crossing', direction)
        owner = Ownership(intent, 7)
        lease = None if phase == 'pre_door' else DoorLease(owner, 'door-07')
        parked = None if phase == 'pre_door' else Parked(owner, 9.7)
        poses = dict(tb1=(*start, direction * math.pi/2, 9.8),
                     tb2=(X + 2., Y, 0., 9.8), tb3=(X - 2., Y, 0., 9.8))
        segment = admit(intent, owner=owner, now_g=9.8, poses=poses, prior_motion_fenced=True,
                        parked=parked, lease=lease, certify=lambda _: True).segment
        self.assertIsNotNone(segment)
        return dict(current_follow_path_uuid=UUID, current_owner=owner, current_lease=lease,
                    command=Command('smoother', self.motion, UUID),
                    permission=FollowPathPermission(UUID, segment, 9.9, 10.1))

    def test_outside_writers_stop_before_door_or_either_pocket(self):
        for source in ('smoother', 'behavior'):
            command = Command(source, self.motion)
            self.assertTrue(self.allowed(command=command))
            for y in (Y, Y - PARK_OFFSET_M, Y + PARK_OFFSET_M):
                with self.subTest(source=source, y=y):
                    self.assertFalse(self.allowed(pose=Pose('tb1', FRAME, 9.96, X, y), command=command))
        pad = PARK_OFFSET_M + GOAL_TOLERANCE_M + self.bound.body_radius_m
        body_clear = replace(self.context['pose'], y=Y - pad - self.bound.stop_travel_m / 2)
        tangent = replace(body_clear, y=Y - pad - self.bound.stop_travel_m)
        farther = replace(tangent, y=tangent.y - .01)
        for command in (self.context['command'], Command('behavior', Velocity(9.95, -.2, .5))):
            self.assertFalse(self.allowed(pose=body_clear, command=command))
            self.assertFalse(self.allowed(pose=tangent, command=command))
            self.assertTrue(self.allowed(pose=farther, command=command))

    def test_nav_lease_only_admits_its_smoother_in_the_protected_area(self):
        crossing = self.owned('crossing')
        nav = dict(current_owner=crossing['current_owner'], current_lease=crossing['current_lease'],
                   current_nav_uuid=UUID, command=Command('smoother', self.motion, nav_uuid=UUID))
        recovery = Command('behavior', self.motion, nav_uuid=UUID)
        self.assertTrue(self.allowed(**(nav | dict(command=recovery))))
        for y in (Y, Y - PARK_OFFSET_M, Y + PARK_OFFSET_M):
            pose = Pose('tb1', FRAME, 9.96, X, y)
            self.assertTrue(self.allowed(**nav, pose=pose))
            for update in (dict(current_nav_uuid='other'), dict(command=recovery), dict(current_lease=None),
                           dict(current_owner=replace(nav['current_owner'], token=10)),
                           dict(current_follow_path_uuid=UUID), dict(measured=replace(self.motion, stamp_g=9.))):
                with self.subTest(y=y, update=update):
                    self.assertFalse(self.allowed(**(nav | update), pose=pose))

    def test_staging_permission_stays_in_the_entry_phase(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                owned = self.owned('pre_door', direction)
                entry = Pose('tb1', FRAME, 9.96, X, Y - direction * PARK_OFFSET_M)
                self.assertTrue(self.allowed(**owned, pose=entry))
                self.assertFalse(self.allowed(**owned, pose=replace(entry, y=Y + direction * PARK_OFFSET_M)))
                self.assertFalse(self.allowed(**owned, pose=replace(
                    entry, x=X + TRACKING_TUBE_M - self.bound.stop_travel_m + .01)))
                self.assertFalse(self.allowed(**(owned | {'current_lease': DoorLease(owned['current_owner'], 'new')}),
                                              pose=entry))
                self.assertFalse(self.allowed(**{k: v for k, v in owned.items() if k != 'current_lease'}, pose=entry))
                # A stage marked as pre-door cannot authorize even a fitted
                # centerline through the door, regardless of the caller's path.
                permission = owned['permission']
                segment = replace(permission.segment, waypoints=((*CENTER, 0.), (X, entry.y, 0.)))
                self.assertFalse(self.allowed(**(owned | {'permission': replace(permission, segment=segment)}),
                                              pose=replace(entry, y=Y)))

    def test_crossing_needs_current_lease_and_attributed_smoother(self):
        owned = self.owned('crossing')
        pose = Pose('tb1', FRAME, 9.96, X, Y)
        self.assertTrue(self.allowed(**owned, pose=pose))
        self.assertFalse(self.allowed(**owned, pose=replace(
            pose, x=X + TRACKING_TUBE_M - self.bound.stop_travel_m + .01)))
        self.assertFalse(self.allowed(**owned, pose=replace(pose, x=X + 2.)))
        self.assertFalse(self.allowed(**owned, pose=pose, bound=replace(
            self.bound, stop_travel_m=TRACKING_TUBE_M + .01)))
        permission, owner = owned['permission'], owned['current_owner']
        for updates in (
            {'current_lease': None},
            {'current_lease': replace(owned['current_lease'], lease_id='old')},
            {'current_owner': replace(owner, token=owner.token + 1)},
            {'robot': 'tb2'},
            {'current_follow_path_uuid': 'another'},
            {'command': Command('smoother', self.motion)},
            {'command': Command('smoother', replace(self.motion, stamp_g=9.89), UUID)},
            {'command': Command('behavior', self.motion, UUID)},
            {'command': Command('behavior', Velocity(9.95, 0., 0.))},
            {'permission': replace(permission, expires_g=NOW)},
            {'permission': replace(permission, segment=replace(permission.segment, waypoints=()))},
        ):
            with self.subTest(updates=updates):
                self.assertFalse(self.allowed(**(owned | updates), pose=pose))

    def test_unknown_or_out_of_bound_inputs_fail_closed_even_far_away(self):
        for updates in (
            {'bound': None}, {'bound': replace(self.bound, binding='')},
            {'bound': replace(self.bound, stop_travel_m=0.)},
            {'bound': replace(self.bound, body_radius_m=.20)},
            {'pose': None}, {'pose': replace(self.context['pose'], frame='map')},
            {'pose': replace(self.context['pose'], robot='tb2')},
            {'pose': replace(self.context['pose'], stamp_g=NOW - .21)},
            {'pose': replace(self.context['pose'], stamp_g=NOW + .01)},
            {'pose': replace(self.context['pose'], x=float('nan'))},
            {'measured': None}, {'measured': replace(self.motion, stamp_g=9.7)},
            {'measured': replace(self.motion, linear_mps=-.26)},
            {'measured': replace(self.motion, angular_radps=1.)},
            {'command': Command('unknown', self.motion)},
            {'command': Command('smoother', replace(self.motion, linear_mps=.26))},
            {'command': Command('smoother', replace(self.motion, angular_radps=True))},
            {'command': Command('smoother', replace(self.motion, stamp_g=9.7))},
        ):
            with self.subTest(updates=updates):
                self.assertFalse(self.allowed(**updates))


if __name__ == '__main__':
    unittest.main()
