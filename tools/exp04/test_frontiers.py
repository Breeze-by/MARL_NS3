"""Deterministic occupancy-only checks for the EXP-04 L5 kernels."""

from itertools import combinations
import math
import unittest

import numpy as np

from net01.candidate_clearance import circular_costmap
from .frontiers import detect, sample_views, visible_unknown


class WavefrontTests(unittest.TestCase):
    def test_seeds_share_only_a_four_connected_free_component(self):
        grid = np.array([[0, 0, -1, 100],
                         [100, 100, 0, -1],
                         [100, 100, -1, 100]])
        seeds = dict(a=(0, 0), b=(0, 1), c=(1, 2))
        partial = detect(grid, dict(a=(0, 0), bad=(0, 2), off=(-1, 0), lost=None))
        self.assertEqual(partial.invalid_seeds, dict(bad='seed_not_free', off='outside_grid', lost='missing_seed'))
        self.assertEqual(partial.free_visited, 2)
        self.assertEqual(partial.regions[0].unknown, ((0, 2),))
        both = detect(grid, seeds)
        self.assertEqual((both.free_visited, both.frontier_visited), (3, 4))
        self.assertEqual([r.robots for r in both.regions], [('a', 'b'), ('c',)])
        self.assertEqual(both.regions[1].unknown, ((0, 2), (1, 3), (2, 2)))
        self.assertEqual(both.regions[1].projected, ((1, 2),))

    def test_opposite_unknown_fronts_do_not_duplicate_the_free_strip(self):
        grid = np.array([[-1]*4, [0]*4, [-1]*4])
        regions = detect(grid, {'a': (1, 0)}).regions
        self.assertEqual([len(r.unknown) for r in regions], [4, 4])
        self.assertEqual([len(r.projected) for r in regions], [4, 0])
        self.assertEqual(regions[0].projected, tuple((1, c) for c in range(4)))

    def test_inflated_wall_removes_the_narrow_connection(self):
        grid = np.zeros((21, 40), dtype=int)
        grid[:, 20] = 100
        grid[6:15, 20] = 0
        grid[:, -1] = -1
        self.assertTrue(detect(grid, {'a': (10, 4)}).regions)
        inflated = circular_costmap(grid, 40, 21, .05, .25)
        self.assertFalse(detect(inflated, {'a': (10, 4)}).regions)
        self.assertFalse(sample_views(((10, 20),), inflated == 0, .05))


class ViewTests(unittest.TestCase):
    def test_padded_edges_and_map_changes(self):
        for width in (9, 23):
            grid = np.zeros((5, width), dtype=np.int16)
            grid[:, -1] = -1
            # The laser origin at column zero is outside the grid.
            self.assertFalse(visible_unknown(grid, (2, 0), .05))
            self.assertIn((2, width-1), visible_unknown(grid, (2, 2), .05))
            grid[:, 4] = 100
            self.assertFalse(visible_unknown(grid, (2, 2), .05))

    def test_first_unknown_only_before_wall_and_within_range(self):
        grid = np.zeros((21, 235), dtype=int)
        grid[:, 16] = -1
        grid[:, 17] = -1
        hits = visible_unknown(grid, (10, 10), .05)
        self.assertIn((10, 16), hits)
        self.assertEqual({c for _, c in hits}, {16})
        grid[:, 14] = 100
        self.assertFalse(visible_unknown(grid, (10, 10), .05))
        grid[:] = 0
        grid[:, 210] = -1
        self.assertFalse(visible_unknown(grid, (10, 10), .05))
        grid[:, 208] = -1
        self.assertIn((10, 208), visible_unknown(grid, (10, 10), .05))

    def test_first_hit_at_block_boundary(self):
        grid = np.zeros((3, 80), dtype=np.int16)
        # The horizontal beam starts at column 9, so its second block starts at 57.
        grid[1, 57] = -1
        self.assertEqual(visible_unknown(grid, (1, 10), .05), {(1, 57)})
        grid[1, 56] = 100
        self.assertFalse(visible_unknown(grid, (1, 10), .05))

    def test_blind_zone_is_not_transparent_or_double_counted(self):
        grid = np.zeros((21, 45), dtype=int)
        grid[10, 15] = -1
        self.assertEqual(visible_unknown(grid, (10, 10), .05), {(10, 15)})
        grid[10, 10] = -1
        self.assertFalse(visible_unknown(grid, (10, 10), .05))

    def test_same_frontier_different_viewpoints_and_stable_sample_budget(self):
        grid = np.zeros((25, 51), dtype=int)
        grid[20:] = -1
        grid[8:19, 12] = 100
        projected = detect(grid, {'a': (10, 4)}).regions[0].projected
        views = sample_views(projected, grid == 0, .05)
        self.assertEqual(views, sample_views(tuple(reversed(projected)), grid == 0, .05))
        self.assertEqual(len(views), 8)
        self.assertTrue(all(r in (19, 13) and grid[r, c] == 0 for r, c in views))
        self.assertTrue(all(math.dist(p, q)*.05 >= .25 for p, q in combinations(views, 2)))
        gains = [len(visible_unknown(grid, p, .05)) for p in views]
        self.assertGreater(max(gains), min(gains))


if __name__ == '__main__':
    unittest.main()
