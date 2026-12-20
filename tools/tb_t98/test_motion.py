"""Deterministic command gating with no Gazebo or ROS process."""
from time import time_ns
import unittest
from unittest.mock import Mock, patch

from .motion import MotionPermission, REVISION, motion_period_ns


class MotionTests(unittest.TestCase):
    def start(self, period=2):
        gate = MotionPermission(motion_period_ns(dict(motion_revision=REVISION,
                                                     decision_period_s=period)), Mock(), Mock())
        gate.clock(5_000_000_000)
        gate.cancel()  # Preflight CancelAll.
        gate.mask_received(25_000_000_000)
        gate.clock(25_000_000_000)
        return gate

    def test_pending_or_rejected_goal_never_opens_drive(self):
        gate = self.start()
        self.assertFalse(gate.permit(time_ns()))
        self.assertFalse(gate.request('late',23_000_000_000))
        self.assertFalse(gate.request('future',25_020_000_000))
        self.assertTrue(gate.request('first',25_000_000_000))
        self.assertFalse(gate.permit(time_ns()))
        gate.response('first',False)
        self.assertFalse(gate.permit(time_ns()))
        gate.clock(25_010_000_000)
        self.assertTrue(gate.request('second',25_010_000_000))
        gate.cancel('second')
        gate.response('second',True)
        self.assertFalse(gate.permit(time_ns()))
        gate.latch.assert_not_called()

    def test_keep_and_terminal_without_next_command_both_periods(self):
        for period in (2,5):
            with self.subTest(period=period):
                gate = self.start(period)
                self.assertTrue(gate.request('one',25_000_000_000))
                queued = time_ns()-1
                gate.response('one',True)
                self.assertFalse(gate.permit(queued))
                for t in range(25_100_000_000,31_000_000_000,100_000_000):
                    gate.clock(t)
                    gate.mask_received(t)
                    self.assertTrue(gate.permit(time_ns()))
                gate.cancel('one')
                gate.stop.assert_called_once()
                self.assertFalse(gate.permit(time_ns()))
                self.assertFalse(gate.request('one',gate.now))
                self.assertTrue(gate.request('two',gate.now))
                gate.response('two',True)
                gate.cancel('one')
                self.assertTrue(gate.permit(time_ns()))

    def test_mask_gap_is_latched_even_after_recovery(self):
        gate = self.start()
        gate.request('one',25_000_000_000)
        gate.response('one',True)
        gate.clock(25_600_000_000)
        self.assertTrue(gate.permit(time_ns()))
        gate.clock(25_610_000_000)
        gate.mask_received(gate.now)
        gate.stop.assert_called_once()
        gate.latch.assert_called_once()
        self.assertEqual(gate.report['fault'],'robot_mask_timeout')
        self.assertFalse(gate.permit(time_ns()))
        self.assertFalse(gate.request('late',gate.now))

    def test_expired_response_and_clock_outage(self):
        gate = self.start()
        gate.request('one',25_000_000_000)
        for t in range(25_500_000_000,27_100_000_000,500_000_000):
            gate.clock(t)
            gate.mask_received(t)
        gate.response('one',True)
        self.assertFalse(gate.permit(time_ns()))
        self.assertEqual(gate.report['fault'],'late_goal_acceptance')
        gate = self.start()
        gate.request('two',25_000_000_000)
        gate.response('two',True)
        with patch('tools.tb_t98.motion.monotonic_ns',return_value=gate.clock_wall+2_000_000_001):
            gate.clock(25_010_000_000)
        self.assertEqual(gate.report['fault'],'robot_clock_timeout')
        gate.latch.assert_called_once()
