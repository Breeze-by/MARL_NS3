"""Boundary cases and closed historical gateway CDRs. No simulator or ROS node."""
import csv
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from tools.tb_t98 import thresholds


REPO = Path(__file__).resolve().parents[2]
NS = 1_000_000_000


def valid(coverage):
    return dict(coverage=coverage, map_quality_valid=True)


class Boundaries(unittest.TestCase):
    def setUp(self):
        stub = patch.object(thresholds, 'measure_cdr', side_effect=lambda data, _: data)
        self.measure = stub.start()
        self.addCleanup(stub.stop)

    def test_last_baseline_and_first_valid_hits(self):
        judge = thresholds.CentralThresholds(None, start_ns=21*NS)
        judge.observe(0, 20*NS, valid(1.))
        judge.observe(1, 21*NS, valid(.98))
        judge.observe(2, 21*NS, valid(.95))
        self.assertIsNone(judge.observe(3, 22*NS, dict(coverage=1., map_quality_valid=False)))
        self.assertEqual((judge.t95['seq'], judge.t95['elapsed_sim_s']), (2, 0.))
        self.assertIsNone(judge.observe(4, 22*NS, valid(.96)))
        hit = judge.observe(5, 23*NS, valid(.98))
        self.assertEqual((hit['seq'],hit['elapsed_sim_s']), (5, 2.))
        self.assertIsNone(judge.observe(6, 24*NS, valid(.91)))
        self.assertIs(judge.summary()['t98'], hit)
        self.assertEqual(self.measure.call_count, 4)

    def test_initial_hit_and_no_later_maps(self):
        judge = thresholds.CentralThresholds(None)
        self.assertIsNone(judge.observe(0, 19*NS, valid(.99)))
        self.assertEqual(judge.seal_baseline()['seq'], 0)
        self.assertIsNone(judge.seal_baseline())
        self.assertEqual(judge.summary()['T98_s'], 0.)
        self.assertEqual(judge.summary()['T95_s'], 0.)

    def test_budget_and_actual_end_are_inclusive(self):
        for end, limit in ((60,60),(140,140),(160,140)):
            with self.subTest(end=end):
                judge = thresholds.CentralThresholds(None, end_ns=end*NS)
                self.assertEqual(judge.observe(0, limit*NS, valid(.98))['elapsed_sim_s'], limit-20)
                judge = thresholds.CentralThresholds(None, end_ns=end*NS)
                judge.observe(0, limit*NS, valid(.955))
                self.assertIsNone(judge.observe(1, limit*NS+1, valid(1.)))
                result = judge.summary()
                self.assertEqual(result['T95_s'], limit-20)
                self.assertIsNone(result['T98_s'])
                self.assertEqual(result['status'], 'not_reached_early_stop' if end<140
                                 else 'not_reached_within_budget')

    def test_no_quality_and_out_of_order(self):
        self.assertEqual(thresholds.CentralThresholds(None).summary()['status'], 'missing_data')
        judge = thresholds.CentralThresholds(None)
        judge.observe(0, 25*NS, dict(coverage=1.,map_quality_valid=False,
                                      map_quality_warnings=['occupied_alignment_p95_above_0.25m']))
        self.assertEqual(judge.summary()['quality_rejections'], {'occupied_alignment_p95_above_0.25m': 1})
        self.assertEqual(judge.summary()['status'], 'missing_data')
        self.assertIsNone(judge.t95)
        for seq, stamp in ((2, 26), (1, 24)):
            with self.assertRaises(ValueError):
                judge.observe(seq, stamp*NS, valid(1.))


class HistoricalCaptures(unittest.TestCase):
    def test_actual_cdr_and_archived_quality(self):
        # The archive contains quality and coverage for every receipt, including
        # samples that the original 95% analysis did not mark as a threshold.
        cases = [('tbfinal16','b3f1a1',16.92,39.42), ('tbfinal16','d3f1a2',94.62,102.12),
                 ('tbfinal16','o1f0a0',80.31,None), ('tbfinal16','d3f1a1',None,None),
                 ('q418','q11',74.40,74.40)]
        for task, name, t95, t98 in cases:
            with self.subTest(task=task, case=name):
                base = REPO/'local-runs'/task
                post = base/'post-exit'/name
                proof = json.loads((post/'proof.json').read_text())
                self.assertTrue(all(proof[k] for k in ('all_owners_writers_gone','copy_complete',
                                                       'original_run_stop_network_qualification')))
                ready = json.loads((base/'ready'/f'{name}.json').read_text())
                reference = thresholds.load_ready_reference(ready, REPO)
                with (post/'T95/central_merged.csv').open() as stream:
                    rows = list(csv.DictReader(stream))
                window = proof['actual_window']
                result = thresholds.audit_capture(base/name/'central-map-capture', reference,
                                                   start_ns=round(window['start']*NS),
                                                   end_ns=round(window['end']*NS))
                n = len(rows)
                for pct, expected in ((95,t95),(98,t98)):
                    hit = result[f't{pct}']
                    self.assertEqual(result[f'T{pct}_s'],expected)
                    first = next((i for i,r in enumerate(rows) if r['map_quality_valid']=='True'
                                  and float(r['coverage']) >= pct/100), None)
                    if first is None:
                        self.assertIsNone(hit)
                        continue
                    row = rows[first]
                    n = first+1 if pct == 98 else n
                    self.assertEqual(hit['cdr_file'], json.loads(row['sources'])[0]['cdr_file'])
                    self.assertEqual(hit['capture_node_sim_ns'], round(float(row['observation_sim'])*NS))
                    self.assertEqual(hit['elapsed_sim_s'], float(row['elapsed_sim_s']))
                    self.assertEqual(hit['coverage'], float(row['coverage']))
                self.assertEqual(result['samples'], n)
                self.assertEqual(result['quality_valid_samples'],
                                 sum(r['map_quality_valid']=='True' for r in rows[:n]))
                self.assertEqual(result['status'], 'reached' if t98 else 'not_reached_within_budget')


if __name__ == '__main__':
    unittest.main()
