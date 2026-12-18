"""Offline checks of stop qualification, the actual decision prefix and first hits."""
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.tb_t98 import audit


def evidence(end=38., reason=audit.EARLY):
    result = dict(end_reason=reason, preflight=True, smoke_started=True, run_integrity=True,
                  observed_stop=True, lifecycle_pause_healthy=True, error=None, hazard=None,
                  autonomy_start_sim=20., sim_elapsed=end-20.)
    host = dict(runner_exit=0, hub_exit=0)
    network = dict(network_run_integrity=True)
    full = reason == audit.BUDGET
    journal = [dict(state='HOST_EXITED', returncode=0),
               dict(state='QUALIFIED_WINDOW' if full else 'STOPPED_WITH_CLOSURE',host_returncode=0)]
    slots = [dict(planned_sim_ns=t*audit.NS, actual_sim_ns=t*audit.NS)
             for t in range(25,140,5) if t < end]
    proof = dict(original_run_stop_network_qualification=full, original_run_integrity=True,
                 original_end_reason=reason, original_run_error=None, original_hazard=None,
                 original_gateway_failure=None, observer_error_events=[],
                 engineering_checks=dict.fromkeys(audit.run.run_batch.ENGINEERING_GATES,True),
                 actual_window=dict(start=20.,end=end,duration=end-20.),
                 actual_attempt_count=len(slots),
                 decision_boundary_barrier=dict(pass_=True,errors=[],matched=slots))
    return proof, journal, result, host, network


def ab_pair(end, reason, threshold):
    hit = dict(seq=10,cdr_file='000010.cdr',capture_node_sim_ns=end*audit.NS,
               elapsed_sim_s=end-20.,coverage=threshold)
    measured = dict(T95_s=end-20., t95=hit, T98_s=None, t98=None, samples=11,
                    quality_valid_samples=8,status='not_reached_within_budget')
    if threshold >= .98:
        measured.update(T98_s=end-20.,t98=hit,status='reached')
    online = dict(deepcopy(measured),session_id=77,start_sim_ns=20*audit.NS,
                  end_reason=reason,bound_sim_ns=end*audit.NS,bound_monotonic_ns=250,
                  t98_available_monotonic_ns=249 if reason==audit.EARLY else 251)
    return online, measured, 77, end*audit.NS, reason


class AuditTests(unittest.TestCase):
    def test_ready_json_path_strings(self):
        with TemporaryDirectory() as directory:
            task = Path(directory)
            case = task/'b1f1a2'
            scene, order = task/'scene.json', task/'order.json'
            ready = dict(tb_t98=dict(id='central-quality-t98-v1'), scene_relative_phase=str(scene),
                         exp02=dict(workorder=str(order)))
            audit.save(task/'ready'/f'{case.name}.json',ready)
            audit.save(scene,dict(id='b'))
            audit.save(order,dict(mode='exploration',window_g=[20,140]))
            # Stop at scene validation, before driver, ROS or CDR access.
            with patch.object(audit.original,'scene_inputs',side_effect=StopIteration) as check:
                with self.assertRaises(StopIteration):
                    audit.evaluate(case,{})
                check.assert_called_once_with(dict(id='b'),ready)
            observed = task/f'analysis-{case.name}'/'observed-window.json'
            with patch.object(audit.physical,'load_case',side_effect=StopIteration):
                with self.assertRaises(StopIteration):
                    audit.physical_audit(case,ready,dict(start=20,end=58.35))
            self.assertEqual(audit.read(observed)['window_g'],[20,58.35])
            self.assertEqual(audit.read(order)['window_g'],[20,140])

    def test_preserve_original_proof_and_require_clean_exit(self):
        for args in (evidence(), evidence(140.,audit.BUDGET)):
            before = deepcopy(args)
            audit.validate_exit(*args)
            self.assertEqual(before,args)
        for key in audit.run.run_batch.ENGINEERING_GATES:
            args = evidence()
            args[0]['engineering_checks'][key] = False
            with self.subTest(gate=key), self.assertRaises(ValueError):
                audit.validate_exit(*args)
        for which,key,bad in ((0,'original_hazard','collision'),(2,'error','timeout'),
                              (2,'end_reason','decision_budget'),(2,'observed_stop',False),
                              (3,'runner_exit',1),(4,'network_run_integrity',False)):
            args = evidence()
            args[which][key] = bad
            with self.subTest(field=key), self.assertRaises(ValueError):
                audit.validate_exit(*args)
        args = evidence()
        args[1][0]['returncode'] = 1
        with self.assertRaises(ValueError):
            audit.validate_exit(*args)
        with self.assertRaises(ValueError):
            audit.validate_exit(*evidence(119.,audit.BUDGET))

    def test_decision_prefix_includes_only_ran_slots(self):
        self.assertEqual(audit.decision_prefix(evidence(22.)[0]),[])
        self.assertEqual(len(audit.decision_prefix(evidence(140.,audit.BUDGET)[0])),23)
        proof = evidence(35.)[0]
        self.assertEqual(audit.decision_prefix(proof),[25*audit.NS,30*audit.NS])
        slots = proof['decision_boundary_barrier']['matched']
        proof['actual_attempt_count'] += 1
        slots.append(dict(planned_sim_ns=35*audit.NS,actual_sim_ns=35*audit.NS))
        self.assertEqual(len(audit.decision_prefix(proof)),3)
        slots[1]['actual_sim_ns'] += 1
        with self.assertRaises(ValueError):
            audit.decision_prefix(proof)
        slots.pop(1)
        proof['actual_attempt_count'] -= 1
        with self.assertRaises(ValueError):
            audit.decision_prefix(proof)

    def test_milestone_only_cannot_stop(self):
        with self.assertRaises(ValueError):
            audit.check_thresholds(*ab_pair(36,audit.EARLY,.95))
        self.assertIsNone(audit.check_thresholds(*ab_pair(140,audit.BUDGET,.97))['T98_s'])
        self.assertEqual(audit.check_thresholds(*ab_pair(140,audit.BUDGET,.98))['T98_s'],120.)
        self.assertEqual(audit.check_thresholds(*ab_pair(36,audit.EARLY,.99))['T98_s'],16.)

    def test_hit_must_match_actual_online_witness(self):
        for field,bad in (('session_id',78),('bound_sim_ns',99),('t95',None),
                          ('t98',None),('T98_s',1.),('t98_available_monotonic_ns',252)):
            args = ab_pair(36,audit.EARLY,.98)
            args[0][field] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                audit.check_thresholds(*args)
        args = ab_pair(36,audit.EARLY,.99)
        args[0]['t98']['seq'] += 1
        with self.assertRaises(ValueError):
            audit.check_thresholds(*args)

    def test_unaligned_contact_and_stop_boundary(self):
        report = dict(qualification=dict(monitored_contact_coverage=False),
                      contact=dict(model_event_counts={}),
                      native_contact=dict(eligible_for_native_stream_comparison=False,
                                          observed_non_ground_episodes=0,witness=dict(packets=0)))
        pair = dict(collision1_name='tb1::body',collision2_name='wall')
        records = [dict(kind='contacts',source_sim_ns=t*audit.NS,states=[pair]) for t in (26,30)]
        with TemporaryDirectory() as directory:
            path = Path(directory)/'observer.jsonl'
            path.write_text(''.join(json.dumps(row,separators=(',',':'))+'\n' for row in records))
            contact,raw,positive = audit.contact_evidence(report,path,26*audit.NS)
            self.assertEqual(raw,1)
            self.assertTrue(positive)
            self.assertIsNone(contact['native'])
            self.assertFalse(audit.contact_evidence(report,path,25*audit.NS)[2])
            report['native_contact']['observed_non_ground_episodes'] = 1
            self.assertTrue(audit.contact_evidence(report,path,25*audit.NS)[2])


if __name__ == '__main__':
    unittest.main()
