"""Real allocator and registry with offline message fixtures. No ROS node."""
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.exp03 import recovery_test as fixture, recovery_fault_test as fault
from tools.exp08 import fixed_hq, fixed_orders


class FixedRuntime(unittest.TestCase):
    def crossing(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        order = fixed_orders.with_clearance(fixed_orders.build('S02','C2'))
        # Start immediately before the eastbound owner's two original legs.
        order['goals'] = [dict(g,goal_id=str(i)) for i,g in enumerate(order['goals'],1) if i>=5]
        order['resource_leasing']['resources']['counterflow']['goal_chains'].pop(0)
        with patch.object(fixture,'RecoveryDispatch',fixed_hq.ClearanceDispatch):
            hq = fixture.HeadquartersFixture(tmp.name,order)
        hq.pose(55.,550,tb1=(-1.6,0.),tb2=(1.2,1.33))
        self.assertEqual(list(hq.decision(55.)['proposals']),['tb1'])
        hq.accept('tb1')
        hq.pose(58.,580,tb1=(-1.2,0.))
        hq.pose(70.,700,tb1=(.1,.05))
        hq.terminal(70.1,4)
        hq.pose(75.,750)
        self.assertEqual(list(hq.decision(75.)['proposals']),['tb1'])
        hq.accept('tb1')
        hq.pose(82.,820,tb1=(1.70,.08))
        return hq

    def test_s02_success_inside_dispatches_only_one_same_lease_extra(self):
        hq = self.crossing()
        original = hq.terminal(82.13,4)
        hq.pose(85.,850)
        self.assertEqual(list(hq.decision(85.)['proposals']),['tb1'])
        self.assertEqual(hq.sends[-1][1],(2.42,0.))
        extra = hq.accept('tb1')
        self.assertNotEqual(original,extra)
        hq.pose(90.,900,tb1=(2.18,0.))
        self.assertFalse(hq.decision(90.)['proposals'])
        hq.terminal(90.1,4)
        for seq in (902,903,904):
            hq.pose(seq/10,seq)
        release, = hq.events_of('exp03_resource_release')
        self.assertEqual((release['uuid'],release['goal_chain']),(extra,['5','6','10']))
        self.assertEqual(len(release['clear_samples']),3)
        hq.pose(95.,950)
        self.assertEqual(list(hq.decision(95.)['proposals']),['tb2'])
        self.assertEqual(len(hq.events_of('exp03_recovery_attempted')),1)

    def test_unverified_motion_identity_or_exit_prevents_clearance(self):
        for reason in ('missing_ack','stale','not_stopped','obstacle','wrong_side','active_handle'):
            with self.subTest(reason=reason):
                hq = self.crossing()
                if reason=='missing_ack':
                    hq.safety.missing_ack.add(('result',2))
                hq.terminal(82.13,4)
                xy = (-1.5,0.) if reason=='wrong_side' else (1.70,.08)
                for seq in (848,849,850):
                    hq.pose(seq/10,seq,tb1=xy,ready=reason!='stale')
                if reason=='not_stopped':
                    hq.allocator.robots['tb1'].velocity = (.03,0.,0.)
                if reason=='obstacle':
                    hq.denied_targets.add((2.42,0.))
                if reason=='active_handle':
                    hq.goal_handles['tb1'] = 'uncertain'
                self.assertFalse(hq.decision(85.)['proposals'])
                self.assertFalse(hq.events_of('exp03_resource_release'))
                self.assertFalse(hq.events_of('exp03_recovery_attempted'))

    def test_s07_exact_handle_then_confirmed_cancel_allows_recovery(self):
        with patch.object(fault,'RecoveryFaultDispatch',fixed_hq.DelayDispatch):
            hq = fault.RecoveryFaultTest.fixture(self)
        hq.pose(70.,700)
        self.assertEqual(len(hq.cancels),1)
        hq.pose(71.,710)
        self.assertEqual(len(hq.cancels),1)
        hq.terminal(71.2,5)
        hq.pose(85.,850)
        self.assertEqual(list(hq.decision(85.)['proposals']),['tb1'])
        self.assertNotEqual(hq.cancels[0][1],hq.accept('tb1'))
        hq.terminal(91.,4)
        for seq in (911,912,913):
            hq.pose(seq/10,seq,tb1=(.97,0.))
        self.assertEqual(len(hq.events_of('exp03_resource_release')),1)
        hq.pose(95.,950)
        self.assertEqual(list(hq.decision(95.)['proposals']),['tb2'])


if __name__ == '__main__':
    unittest.main()
