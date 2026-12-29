"""No ROS processes or simulated work orders."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from net01.fixed_startup import install_startup_gate
from net01.time_control_state import TimeControlState
from tools.tb_t98 import cadence, motion
from . import __main__ as entry, grid


BASE = entry.study.read(entry.study.baseline.TEMPLATE)['startup_contract']


class RateTests(unittest.TestCase):
    def test_each_full_grid_reaches_the_allocator_at_every_barrier(self):
        for ms in grid.PERIODS_MS:
            period = ms * 1_000_000
            with self.subTest(ms=ms):
                contract = grid.contract(BASE, ms / 1000)
                config = grid.settings(ms)
                node = Mock()
                node.events.name = 'controller/events.jsonl'
                gate = install_startup_gate(node, dict(id='test', startup_contract=contract, native_step_quantum_ns=10_000_000))
                clock = node.get_clock().now()
                controller = TimeControlState(40_000_000)
                controller.configure_attempt_barrier(20, 'test', contract)
                expected = range(20_000_000_000 + period, 140_000_000_000, period)
                for ns in expected:
                    clock.nanoseconds = controller.physical_ns = ns
                    gate.tick()
                    ack = dict(session_id=20, execution_profile='test',
                               planned_sim_ns=ns, actual_sim_ns=ns)
                    self.assertTrue(controller.attempt_enter(ack, 0)[0])
                clock.nanoseconds = 140_000_000_000
                gate.tick()
                self.assertTrue(gate.permission_closed)
                self.assertEqual(gate.next_slot, controller.attempt_barrier['next_slot_ns'])
                self.assertEqual(node.decision_callback.call_count, len(expected))
                self.assertEqual(config['scheduled_attempts'], len(expected))
                self.assertEqual(config['episode_decisions'], max(130, len(expected)))
                self.assertEqual(config['goal_ttl_ns'], period)
        for bad in (0, .15, .70000001, 1.1, True, '0.1'):
            with self.assertRaises(ValueError):
                grid.schedule_ns(bad)
        with self.assertRaises(ValueError):
            cadence.contract(BASE, .1)  # Released module remains unchanged.

    def test_mounted_code_and_original_late_goal_interlock(self):
        with TemporaryDirectory() as tmp:
            task = Path(tmp)
            comm = task / 'comm'
            comm.mkdir()
            (comm / "__init__.py").touch()
            (task / 'shim').mkdir()
            (task / 'shim/bwrap').write_text("if True:\n        sidecar = '/mnt/net01/time_controller.py'\n")
            for path in ('tools/tb_compare/hq.py', 'tools/tb_t98/ports.py'):
                (comm / Path(path).name).write_text((entry.study.REPO / path).read_text())
            entry.overlay(task, grid.settings(100))
            with patch.object(sys, 'path', [tmp, *sys.path]):
                from comm import cadence as local, motion as vehicle
                self.assertEqual(local.contract(BASE, .1), grid.contract(BASE, .1))
                period = vehicle.motion_period_ns(dict(motion_revision=motion.REVISION, decision_period_s=.1))
                vehicle_gate = vehicle.MotionPermission(period, Mock(), Mock())
            self.assertIn('episode_decisions=1199', (comm / 'hq.py').read_text())
            self.assertEqual(period, 100_000_000)
            stamp = 21_000_000_000
            vehicle_gate.mask_received(stamp)
            vehicle_gate.clock(stamp)
            self.assertFalse(vehicle_gate.request('stale', stamp - period))
            self.assertTrue(vehicle_gate.request('pending', stamp))
            vehicle_gate.clock(stamp + period)
            vehicle_gate.response('pending', True)
            self.assertEqual(vehicle_gate.report['fault'], 'late_goal_acceptance')
            vehicle_gate.latch.assert_called_once()

    def test_subprocesses_use_the_same_grid_and_retain_physical_exit_code(self):
        cmd = entry.invoke_command(['python', '-B', 'tools/exp02/run.py', '--task', 'tbtest', 'run', 'x1f1a2'])
        self.assertEqual(cmd[2:5], ['-m', 'tools.tb_rate', '--physical'])
        plan = dict(tb_rate=grid.settings(300), tb_light=dict(profile='light'), decision_period_s=.3)
        order = dict(ready=dict(tb_rate=plan['tb_rate'], tb_wifi=dict(mode='good')))

        def closed():
            self.assertEqual(list(cadence.schedule_ns(.3)), list(grid.schedule_ns(.3)))
            self.assertEqual(cadence.contract(BASE, .3)['decision_period_ns'], 300_000_000)
            self.assertEqual(sys.argv[1:], cmd[5:])
            return 2

        with (patch.object(entry.study, 'read', side_effect=[plan, order]),
              patch.object(entry.study.run, 'main', closed),
              patch.object(sys, 'argv', cmd[3:])):
            self.assertEqual(entry.main(), 2)
        command = ['bash', 'net01/ros-python.sh', '-m', 'tools.tb_light', '--evaluate', 'good', 'local-runs/tbtest/x1f1a2']
        self.assertEqual(entry.invoke_command(command)[3:], ['tools.tb_rate', *command[4:]])
