"""Run from the project root with net01/ros-python.sh -m unittest tools.exp04.test_adapter."""
import json
import unittest

import numpy as np

from candidate_clearance import candidate_costmap_scope
from multi_robot_exploration.allocation import Allocator
from room_coordination import route_admission
from tools.exp03.exploration_shadow import observe_routes
from .adapter import install_allocator


def fixture(variant, grid, local=None):
    class Room(Allocator):
        pass
    route_admission.install_allocator(Room)
    if variant:
        install_allocator(Room, variant)
    a = Room(robot_ids=('tb1',), candidate_mode='rl04_approach_v2',
             emit=lambda event: json.dumps(event, allow_nan=False),
             local_navigation_grid=lambda robot, m: grid if local is None else local,
             navigation_path_budget_m=23.4)
    a.room_coordination_active = lambda: False
    a.initial_route_conflicts = (1.5, .55)
    a.self_body_route_exclusion = a.planner_goal_admissibility = True
    a.update_map(grid, .05, (0., 0.), 1.)
    a.update_robot('tb1', (.525, .525, 0.), 1., (0., 0., 0.))
    a.tick(1.)
    return a


def observe(a):
    with candidate_costmap_scope(.25):
        return observe_routes(a, capture_local_routes=True)


def patches():
    grid = np.zeros((58, 86), dtype=int)
    for r in (18, 40):
        for c in (20, 42, 64):
            grid[r, c] = -1
    return grid


class AdapterTest(unittest.TestCase):
    def test_f0_unchanged_and_grid_route_capture(self):
        grid = patches()
        original, routes = observe(fixture(None, grid))
        adapted, captured = observe(fixture('F0', grid))
        self.assertTrue(all(routes))
        self.assertEqual(captured, routes)
        for key in original.keys() - {'map'}:
            self.assertEqual(original[key], adapted[key], key)

    def test_no_unsafe_goal(self):
        grid = np.zeros((32, 60), dtype=int)
        grid[:, 45:] = -1
        barrier = grid.copy()
        barrier[:, 26] = 100
        low = grid.copy()
        low[:, 41] = 100
        for variant in ('F0', 'F1', 'F2'):
            with self.subTest(variant=variant):
                self.assertTrue(observe(fixture(variant, grid))[0]['candidates'])
                self.assertFalse(observe(fixture(variant, barrier))[0]['candidates'])
                self.assertFalse(observe(fixture(variant, grid, low))[0]['candidates'])

    def test_limit_precedes_route_veto_and_mask(self):
        for variant in ('F0', 'F1', 'F2'):
            a = fixture(variant, patches())
            vetoes = []
            def admit(candidate, route):
                vetoes.append(candidate['position'])
                return len(vetoes) > 1
            a.active_route_guard = lambda: admit
            obs, routes = observe(a)
            stages = a.exp04_audit.robots['tb1']
            self.assertTrue(all(routes))
            self.assertEqual(stages['groups_before_cap'], 6)
            self.assertEqual(stages['groups_after_cap'], 5)
            self.assertEqual(stages['lost_at_cap'], 1 + stages['extra_lost_at_cap'])
            self.assertEqual(stages['route_rejected'], 1)
            self.assertEqual(obs['action_mask'], ((False, True, True, True, True),))
            if variant == 'F2':
                self.assertGreater(stages['extra_lost_at_cap'], 0)
                for c in obs['candidates']:
                    self.assertAlmostEqual(c['information_gain_proxy_m2'], 4*.05**2)
                    self.assertGreater(c['visible_unknown_area_m2'], 0.)

    def test_f2_sample_miss_is_not_a_cap_loss(self):
        grid = np.zeros((40, 40), dtype=int)
        grid[:, 30:] = -1
        for variant in ('F1', 'F2'):
            a = fixture(variant, grid)
            a.local_goal_valid = lambda robot, x, y: abs(x-1.475)<1e-6 and abs(y-.075)<1e-6
            obs, _ = observe(a)
            stats = a.exp04_audit.robots['tb1']
            self.assertEqual(stats['legal_boundary_groups'], 1)
            self.assertEqual(stats['missed_legal_groups'], int(variant == 'F2'))
            self.assertEqual(stats['lost_at_cap'], 0)
            self.assertEqual(obs['wait_mask'], (variant == 'F2',))


if __name__ == '__main__':
    unittest.main()
