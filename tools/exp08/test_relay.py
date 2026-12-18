"""Robot-side grant and replacement path checks, no node or simulation."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from tools.exp03.exploration_fence import Pose, Command, Velocity
from . import relay
from .explore_config import VERSION


class RelayChecks(unittest.TestCase):
    def setUp(self):
        self.uuid = 'bc'*16
        self.row = dict(version=VERSION, waiting_xy=[], robot='tb1', seq=7, issued_g=31., expires_g=31.25,
                        action=dict(uuid=self.uuid, token=1, request_g=30., target=[2.,0.]),
                        lease=dict(robot='tb1', token=1, lease_id='L:r:1',
                                   bounds=[-.25,-.25,.25,.25],exit_side='xmax'))
        self.permit = relay.decode(self.row, 'tb1')
        self.move = Velocity(31., .18, 0.)
        self.measured = Velocity(31., .16, 0.)

    def allowed(self, p, pose, source='smoother', *, current=None):
        return relay.allows_command(robot=pose.robot, pose=pose, measured=self.measured, now_g=31.,
            command=Command(source, self.move, nav_uuid=p.nav_uuid), bound=relay.BOUND,
            current_lease=p.lease, current_owner=p.owner, current_nav_uuid=current)

    def test_verified_uuid_and_expiry(self):
        a = relay.ActionSource()
        a.status('navigate', {self.uuid:2}, 50)
        self.assertTrue(a.admits('smoother', 51, 52, .25, self.permit))
        self.assertFalse(a.admits('smoother', 50, 52, .25, self.permit))
        self.assertFalse(a.admits('smoother', 51, 52, .25, None))
        self.assertFalse(a.admits('behavior', 51, 52, .25, replace(self.permit, active_uuid='ab'*16)))
        with self.assertRaises(ValueError):
            relay.decode(dict(self.row, expires_g=35.), 'tb1')
        with self.assertRaises(ValueError):
            relay.decode(dict(self.row, lease=dict(self.row['lease'],token=2)), 'tb1')
        state = relay.DriveState()
        state.received_permit(self.row, 'tb1', 100, nav_lease=True)
        state.received_permit(dict(self.row,seq=6,action=None), 'tb1', 101, nav_lease=True)
        self.assertEqual(state.permit, (self.permit, 100))

    def test_drive_and_recovery_writers(self):
        pose = Pose('tb1','merge_map',31.,0.,0.)
        self.assertTrue(self.allowed(self.permit, pose, current=self.uuid))
        self.assertFalse(self.allowed(self.permit, pose, current='fc'*16))
        self.assertFalse(self.allowed(self.permit, replace(pose,stamp_g=30.8), current=self.uuid))
        other = relay.decode(dict(self.row,robot='tb2'), 'tb2')
        for source in ('smoother','behavior'):
            self.assertFalse(self.allowed(other,replace(pose,robot='tb2',x=.67),source))
            self.assertTrue(self.allowed(other,replace(pose,robot='tb2',x=.69),source))

    def test_local_plan_replacements(self):
        p = self.permit
        path = [(-1.,0.), (2.,0.)]
        self.assertIsNone(relay.plan_reason(p, (30.,path), 31., (-1.,0.)))
        parked = replace(p,waiting_xy=((1.,.70),))
        self.assertEqual(relay.plan_reason(parked,(30.,path),31.,(-1.,0.)),
                         'replacement_into_waiting_position')
        self.assertEqual(relay.plan_reason(p, (29.,path), 31., (-1.,0.)), 'plan_stale')
        self.assertEqual(relay.plan_reason(p, (30.,path), 32.01, (0.,0.)), 'plan_stale')
        self.assertEqual(relay.plan_reason(p, (30.,path), 31., (0.,.5)), 'plan_deviation')
        self.assertEqual(relay.plan_reason(p, (30.,[(0.,0.)]), 31., (0.,0.)), 'plan_endpoint')
        stopped = replace(p, target=(.8,0.))
        self.assertEqual(relay.plan_reason(stopped,(30.,[(0.,0.),(.5,0.)]),31.,(0.,0.)),
                         'plan_exit_obstructed')
        other = relay.decode(dict(self.row,robot='tb2'), 'tb2')
        self.assertEqual(relay.plan_reason(other,(30.,path),31.,(-1.,0.)), 'replacement_into_unleased_area')
        ordinary = relay.decode(dict(self.row,lease=None), 'tb1')
        self.assertIsNone(relay.plan_reason(ordinary,None,31.,(-1.,0.)))

    def test_existing_driver_watch_retained(self):
        watch = relay.base.DriverWatch
        def check():
            self.assertEqual(relay.base.private_topic('tb3','smoother'),'/tb3/exp08/smoother_cmd_vel')
            state = relay.base.DriveState()
            self.assertIsInstance(state.action, relay.ActionSource)
            self.assertIsInstance(state.driver, watch)
            self.assertIs(relay.base.allows_command, relay.allows_command)
        with patch.object(relay.base, 'main', check):
            relay.main()


if __name__ == '__main__':
    unittest.main()
