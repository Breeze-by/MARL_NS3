"""Targeted simulation transport tests. No robot, Gazebo or hardware."""
from time import time_ns
import unittest
from unittest.mock import Mock,patch

from tools.tb_comm import limits
from tools.tb_t98 import motion,test_gateway
from . import robot


class HoldTest(unittest.TestCase):
    def test_mask_hold_does_not_grant_or_renew_goal(self):
        gate_type = motion.MotionPermission
        with (patch.object(motion,'MASK_MAX_AGE_NS',motion.MASK_MAX_AGE_NS),
              patch.object(gate_type,'clock',gate_type.clock),
              patch.object(gate_type,'mask_received',gate_type.mask_received),
              patch.object(gate_type,'halt',gate_type.halt)):
            limits.install_ports()
            robot.install_ports()
            gate = gate_type(5_000_000_000,Mock(),Mock())
            gate.clock(motion.START_NS)
            self.assertEqual(gate.report['fault'],'robot_mask_timeout')
            gate = gate_type(5_000_000_000,Mock(),Mock())
            gate.mask_received(motion.START_NS)
            gate.clock(motion.START_NS+900_000_000)
            self.assertFalse(gate.permit(time_ns()))
            self.assertTrue(gate.request('goal',gate.now))
            gate.response('goal',True)
            gate.clock(27_000_000_000)
            self.assertTrue(gate.permit(time_ns()))
            self.assertEqual(gate.mask,motion.START_NS)
            self.assertEqual(gate.report['mask_age']['max_ns'],7_000_000_000)
            self.assertEqual(gate.report['events'][0]['kind'],'stale_motion_mask')
            cmd = Mock()
            cmd.linear.x,cmd.angular.z = .1,0.
            robot.note_command(gate,cmd)
            self.assertEqual(gate.report['events'][-1]['kind'],'command_with_stale_mask')
            gate.mask_received(gate.now)
            self.assertEqual(gate.report['events'][-1]['kind'],'held_mask_replaced')
            self.assertEqual(gate.report['events'][-1]['previous_ns'],motion.START_NS)
            gate.cancel('goal')
            self.assertFalse(gate.request('goal',gate.now))
            self.assertFalse(gate.request('other',motion.START_NS))
            self.assertFalse(gate.permit(time_ns()))
            gate.clock(motion.START_NS)
            self.assertEqual(gate.report['fault'],'robot_clock_rollback')
            gate.latch.assert_called_once()

    def test_guard(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_hold.test_robot import HoldTest; HoldTest().guard()')

    def guard(self):
        limits.install_gateway()
        robot.install_gateway()
        from action_wire import ActionWire
        from delivery_guard import DeliveryGuard
        stamp = 20_000_000_000
        profile = dict(health_mask_receipt_clock='R-ros-sim-v1',receipt_freshness=limits.RECEIPT,
                       progress_wall_timeout_s=2)
        guard = DeliveryGuard(1,7,lambda:stamp/1e9,Mock(),execution_profile=profile,sim_now_ns=lambda:stamp)
        guard.control_state(dict(session_id=7,failure=None,mode='RUN'))
        self.assertFalse(guard.arm())
        stamps = dict.fromkeys(('tb1','tb2','tb3'),20.)
        state = dict(ready=True,sequence=1,generated_sim=20.,odom_stamps=stamps,correction_stamps=stamps)
        mask = dict(robot='tb1',session_id=7,bound_state=state)
        guard.receive_health(state)
        guard.receive_bound(mask)
        self.assertTrue(guard.arm())
        stamp += 3_000_000_000
        self.assertTrue(guard.may_send_goal())
        self.assertIs(guard.mask,mask)
        self.assertEqual(guard.health_receipt_sim_ns,20_000_000_000)
        self.assertEqual([e['kind'] for e in guard.events],['armed','stale_health','stale_mask'])
        fresh_id = dict(mask,bound_state=dict(state,sequence=2))
        self.assertTrue(guard.receive_bound(fresh_id))
        self.assertFalse(guard.receive_bound(mask))
        self.assertIs(guard.mask,fresh_id)
        self.assertFalse(guard.receive_bound(dict(mask,session_id=8)))
        self.assertEqual(guard.fault,'mask_binding_robot_or_epoch_mismatch')
        action = Mock(robot=None,robots=(1,2),ready={1:True,2:False},ready_received={1:20_000_000_000},
                      ready_sequence={1:55},business_clock_basis='ros-sim-v1',timeout=800_000_000)
        action.now.return_value = stamp
        ActionWire.poll_readiness(action)
        action._set_ready.assert_not_called()
        action._transport_event.assert_called_with('stale_readiness',robot=1,gap_ns=3_000_000_000,
                                                   receipt_ns=20_000_000_000,rpc_id=55)
