"""Offline regression checks for simulation-only receipt holding."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from tools.tb_comm import limits, wire
from tools.tb_t98 import gateway_audit
from . import audit


class AuditTest(unittest.TestCase):
    def test_observer_holds_real_samples_only(self):
        class Observer:
            phase = 'autonomous_exploration'
            sim = 25.
            peer_guard = integer_sim_receipt = True
            peer_received_sim_ns = 20_000_000_000
            peer_heartbeat_limit_ns = 800_000_000
            latest = {'merge_map/map':1.}
            event = Mock()

            def sim_peer_error(self):
                return 'original check'

            def ready(self):
                return ['merge_map/map','tb1/map','tb2/contacts']

            def get_clock(self):
                return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=25_000_000_000))

        robots = gateway_audit.ROBOTS
        peer = SimpleNamespace(ROBOTS=robots,CLOCK_QUANTUM=.1,CORRECTION_FUTURE=.3,
                               state_fresh=lambda state,now:False)
        with patch.dict(sys.modules,peer_keepout=peer):
            audit.install_observer(Observer)
        node = Observer()
        node.peer_state = None
        self.assertEqual(node.sim_peer_error(),'original check')
        stamps = dict.fromkeys(robots,20.)
        state = dict(sequence=15,generated_sim=20.,ready=True,odom_stamps=stamps,correction_stamps=stamps)
        node.peer_state = state
        self.assertIsNone(node.sim_peer_error())
        self.assertIsNone(node.sim_peer_error())
        self.assertEqual(node.peer_received_sim_ns,20_000_000_000)
        self.assertEqual(node.event.call_count,1)
        self.assertEqual(node.ready(),['tb1/map','tb2/contacts'])
        node.latest = {}
        self.assertIn('merge_map/map',node.ready())
        for changes in (dict(ready=False),dict(generated_sim=26.)):
            with patch.dict(state,changes):
                self.assertEqual(node.sim_peer_error(),'original check')
        node.phase = 'preflight'
        self.assertEqual(node.sim_peer_error(),'original check')

    def test_mask_evidence_and_missing_source(self):
        post = gateway_audit.post_case
        with (patch.multiple(limits,install_audit=audit.install_audit,evidence=audit.evidence),
              patch.object(post,'freshness_application_proof',post.freshness_application_proof),
              patch.multiple(gateway_audit,check_masks=gateway_audit.check_masks,
                             check_topics=gateway_audit.check_topics)):
            limits.install_audit()
            wire.install_audit('d0',1)
            state = dict(sequence=1,ready=True,generated_sim=20.,
                         odom_stamps=dict.fromkeys(gateway_audit.ROBOTS,18.),
                         correction_stamps=dict.fromkeys(gateway_audit.ROBOTS,18.))
            source,frames,mask,records,health,ports = [],[],[],[],[],{}
            for i,r in enumerate(gateway_audit.ROBOTS,1):
                source.append(dict(session_id=7,robot=r,bound_state=state,mask_cdr_sha256='m',health_cdr_sha256='h'))
                frames.append(dict(sequence=i,flow=20*i+10,receiver=i))
                mask.append(dict(native=dict(frames[-1],native_id=i),binding=source[-1],accepted=True,
                                 accept_bound_after_monotonic_ns=1))
                records.append(dict(kind='tb_t98_mask_ingress',native_id=i,robot=r,sequence=1,mask_cdr_sha256='m'))
                health.append(dict(flow=i*20+11,endpoint_capture_monotonic_ns=1,cdr_sha256='h'))
                ports[r] = dict(to_robot={f'/{r}/peer_keepout_mask':1},mask_cdr_sha256=['m'],
                                mask_publish_monotonic_ns=[2],mask_publish_sim_ns=[20_000_000_000])
            policy = dict(kind='study_readiness',limit_ns=800_000_000,business_clock_basis='ros-sim-v1')
            gateway = dict(topics={'C':dict(captured=health)},records=records,bound_masks=mask,guards={},
                           action_reliability={'C':dict(events=[policy])})
            saved = dict(saved=True,rows=1,last_sequence=1,mask_records=3,pending_undelimited_masks=0)
            queue = dict(frames=frames,close=dict(begin_monotonic_ns=3))
            def check():
                data = dict(end_sim_ns=30_000_000_000,errors=[])
                with (patch.object(gateway_audit,'read',return_value=saved),
                      patch.object(gateway_audit,'jsonl',side_effect=[[state],source])):
                    gateway_audit.check_masks(Path(),gateway,queue,7,ports,data)
                return data
            result = check()
            self.assertEqual(result['errors'],[])
            self.assertEqual(result['masks']['tb1']['phases']['autonomy']['over_study_source_age'],1)
            for collection in (frames,mask,records):
                collection.pop()
            with self.assertRaisesRegex(ValueError,'Missing accepted masks'):
                check()


if __name__=='__main__':
    unittest.main()
