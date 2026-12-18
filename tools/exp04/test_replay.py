"""Run via net01/ros-python.sh -m unittest tools.exp04.test_replay."""
from pathlib import Path
import unittest

from .replay import iter_snapshots, observe, verify


CASE = Path('local-runs/e03fix/r07')


@unittest.skipUnless((CASE / 'bag').is_dir(), 'requires retained R07 receipts')
class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        snapshots = iter_snapshots(CASE)
        cls.own = next(snapshots)
        cls.shared = next(s for s in snapshots if s.decision['decision_id'] == 4)

    def test_independent_allocators_and_exact_costs(self):
        first, second = self.own.allocator(), self.own.allocator()
        self.assertIsNot(type(first), type(second))
        observation = observe(first)
        self.assertEqual(second.decision_id, 0)
        result = verify(self.own, allocator=first, observation=observation)
        self.assertFalse(result['shared'])
        self.assertEqual((result['candidates'], result['approach']), (7, 1))
        altered = [dict(row) for row in observation['candidates']]
        altered[0]['path_cost_estimate_m'] += 1e-10
        with self.assertRaisesRegex(ValueError, 'candidates'):
            verify(self.own, allocator=first, observation=dict(observation, candidates=altered))

    def test_shared_plan_veto_and_dispatch_are_separate(self):
        result = verify(self.shared)
        self.assertTrue(result['shared'])
        self.assertEqual((result['route_checks'], result['route_vetoes']), (10, 3))
        self.assertEqual(result['choices'], (0, -1, 12))
        self.assertEqual(result['historical_dispatch_choices'], [0, -1, -2])
