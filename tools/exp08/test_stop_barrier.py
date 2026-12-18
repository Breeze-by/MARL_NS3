import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from net01.time_control_state import TimeControlState
from tools.exp08.stop_barrier import retire

NS = 1_000_000_000


class StopBarrierTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root/'d1/controller').mkdir(parents=True)
        self.request = root/'d1/t98-stop-request.json'
        self.spin = root/'d1/controller/graceful-spin.json'
        self.request.write_text(json.dumps(dict(session_id=6, pid=41, requested_ns=10, bound_ns=94650000000)))
        self.evidence = dict(pid=41, stop_requested=True, context_ok_at_boundary=True,
                             signal_requests=[dict(signal=2, handler_monotonic_ns=12)],
                             spin_boundary_exit_monotonic_ns=13, spin_adapter_finished_monotonic_ns=14)
        self.spin.write_text(json.dumps(self.evidence))
        s = self.state = TimeControlState(progress_wall_timeout_ns=2*NS)
        s.configure_attempt_barrier(6, 'test', dict(first_decision_ns=95*NS,
            decision_period_ns=5*NS, decision_permission_end_ns=140*NS))
        s.physical_ns = s.clock_ns = s.native_ns = 95*NS
        s.native_ready = True
        s.anchor = 0
        s.attempt_barrier_wait_ns = 20
        self.ctrl = SimpleNamespace(output=root/'d1.time-control/coordinator.json', state=s, record=Mock())

    def retire(self, now=100):
        with patch('tools.exp08.stop_barrier.time.monotonic_ns', return_value=now):
            retire(self.ctrl)

    def test_dispatch_stopped(self):
        s = self.state
        self.assertFalse(s.can_step(100))
        self.retire()
        self.assertTrue(s.can_step(100))
        self.assertFalse(s.authority_exited)
        self.assertEqual(self.ctrl.retired_barrier['next_slot_ns'], 95*NS)
        self.assertIsNone(s.attempt_barrier_wait_ns)
        self.assertEqual((s.clock_ns, s.native_ns, s.physical_ns), (95*NS,)*3)
        s.observe_motion_armed(100)
        self.assertEqual(s.check_progress(2*NS+101), 'actual_clock_progress_wall_timeout')

    def test_incomplete_or_wrong_exit(self):
        self.spin.write_text('{')
        self.retire()
        for change in [dict(pid=40), dict(stop_requested=False), dict(exception_type='Error'),
                       dict(spin_boundary_exit_monotonic_ns=5)]:
            self.spin.write_text(json.dumps(dict(self.evidence, **change)))
            self.retire()
        self.assertEqual(self.state.attempt_barrier_wait_ns, 20)
        self.ctrl.record.assert_not_called()

    def test_budget_stop(self):
        self.request.unlink()
        self.retire()
        self.assertFalse(self.state.can_step(100))

    def test_late_exit(self):
        self.retire(2*NS+21)
        self.assertEqual(self.state.failure, 'fixed_attempt_entry_ACK_wall_timeout')
        self.ctrl.record.assert_not_called()

    def test_pending_ack(self):
        self.state.attempt_barrier_pending = {'planned_sim_ns':95*NS}
        self.retire()
        self.assertEqual(self.state.attempt_barrier_wait_ns, 20)
