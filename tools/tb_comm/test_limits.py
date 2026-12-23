"""Study gate boundaries and per-process freshness proofs. No simulation."""
from time import time_ns
import unittest
from unittest.mock import Mock, patch

from tools.tb_t98 import gateway_audit, motion
from . import limits


class LimitTests(unittest.TestCase):
    def test_mask_age_does_not_grant_motion_or_hide_a_timeout(self):
        with (patch.object(motion,'MASK_MAX_AGE_NS',motion.MASK_MAX_AGE_NS),
              patch.object(motion.MotionPermission,'clock',motion.MotionPermission.clock)):
            limits.install_ports()
            gate = motion.MotionPermission(5_000_000_000,Mock(),Mock())
            gate.mask_received(19_900_000_000)
            gate.clock(20_510_000_000)
            self.assertFalse(gate.permit(time_ns()))
            self.assertEqual(gate.report['mask_age']['over_600ms_ticks'],1)
            self.assertTrue(gate.request('goal',gate.now))
            gate.response('goal',True)
            gate.clock(20_700_000_000)
            self.assertTrue(gate.permit(time_ns()))
            gate.clock(20_710_000_000)
            gate.mask_received(gate.now)
            self.assertEqual(gate.report['fault'],'robot_mask_timeout')
            self.assertFalse(gate.permit(time_ns()))
            gate.latch.assert_called_once()

    def test_all_four_applied_limits_and_owned_pid_required(self):
        post = gateway_audit.post_case
        ready = dict(network=dict(execution_profile='study'),source_freshness=limits.SOURCE,
                     receipt_freshness=dict(limits.RECEIPT,id='ros-delay-finite-sim-receipt-v1'))
        owners = dict(Gateway='Gateway_C91_R92',Observer='NetworkObserver_R92',HQ='HQ',BoundPeer='BoundPeer')
        records = {}
        for pid,(role,owner) in enumerate(owners.items(),1):
            actual = {}
            if role=='Gateway':
                actual = {str(r):dict(health_receipt_limit_sim_s=.8,mask_receipt_limit_sim_s=.8,
                                      health_receipt_limit_ns=800_000_000,mask_receipt_limit_ns=800_000_000,
                                      integer_ros_receipt=True) for r in (1,2,3)}
            elif role=='Observer':
                actual = dict(observer_heartbeat_limit_sim_s=.8,observer_heartbeat_limit_ns=800_000_000,
                              integer_ros_receipt=True)
            receipt = dict(policy=ready['receipt_freshness'],producer_function_copied_binding=.8,
                           module_projected_odom_receipt_s=dict(peer_keepout=.8,business_peer=.8),
                           applicable_instance_limits=actual)
            applied = {m:dict(ODOM_MAX_AGE=1.4,CORRECTION_MAX_AGE=1.55) for m in ('peer_keepout','business_peer')}
            records[role] = [dict(owner=owner,pid=pid,execution_profile='study',policy=limits.SOURCE,
                                  applied=applied,receipt_freshness_applied=receipt,
                                  state_fresh_uses_peer_module_globals=True)]
        args = (ready,dict(physical_path='A1'),records,{1,2,3,4},dict(HQ=[3],Gateway=[1]),False)
        with (patch.object(post,'freshness_application_proof',post.freshness_application_proof),
              patch.object(gateway_audit,'check_masks',gateway_audit.check_masks)):
            limits.install_audit()
            self.assertTrue(post.freshness_application_proof(*args)['pass_'])
            records['HQ'][0]['pid'] = 1
            self.assertFalse(post.freshness_application_proof(*args)['pass_'])
            records['HQ'][0]['pid'] = 3
            records['BoundPeer'][0]['receipt_freshness_applied']['producer_function_copied_binding'] = .5
            self.assertFalse(post.freshness_application_proof(*args)['pass_'])
