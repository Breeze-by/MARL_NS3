"""Offline F1+A2 replay up to release-X3's sixth dispatch. No simulator inputs."""
import gzip
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from nav import faster_frontier, fleet_frontier
from nav.early_review import Explorer


ROOT = Path('/media/study/deploy06/release-x3')


def nearest_occupied(grid, origin, res, xy):
    centers = (np.argwhere(grid == 100)[:, ::-1] + .5) * res + origin
    return np.linalg.norm(centers - xy, axis=1).min()


class SharedTurnTest(unittest.TestCase):
    def test_sixth_dispatch(self):
        order = json.loads((ROOT / 'order.json').read_text())
        events = json.loads((ROOT / 'trial.json').read_text())['events']
        starts = {int(i): p for i, p in order['starts'].items()}
        sent = {args[0]: tuple(args[1:3]) for _, _, kind, *args in events if kind == 'sent'}
        if not fleet_frontier.fleet_allocator.cache_info().currsize:
            faster_frontier.install()
        pair = [Explorer(starts), Explorer(starts)]
        for ex, shared in zip(pair, (False, True)):
            ex.shared_clearance = shared
            self.addCleanup(ex.worker.shutdown)

        grids = {}
        pending = {}
        with patch.object(fleet_frontier.FleetAudit, 'observation_radius', order['observation_radius_m']), \
                gzip.open(ROOT / 'maps.jsonl.gz', 'rt') as stream:
            current = json.loads(next(stream))
            for t, i, kind, *args in events:
                if kind == 'sent':
                    pending[i] = args[0]
                if kind != 'decision':
                    continue
                row = args[0]
                while current[0] <= t:
                    at, robot, msg = current
                    if at == t and msg['stamp'] > row['map_stamps'][robot - 1]:
                        break
                    grids[robot] = msg
                    current = json.loads(next(stream))
                self.assertEqual([grids[j]['stamp'] for j in (1, 2, 3)], row['map_stamps'])
                # The first two navigation tasks remain active until after seq 6.
                # Only x,y are archived here. Yaw, freshness and UUID placeholders
                # satisfy the compute API, not the live motion or cancellation gate.
                states = {j: dict(x=x, y=y, yaw=0., stamp=t, ready=True, fault=False,
                                  status='active' if j in pending else 'succeeded',
                                  seq=pending.get(j, j), uuid=str(j))
                          for j, (x, y) in enumerate(row['stationary_poses'], 1)}
                for ex in pair:
                    result, _, targets = ex.compute(t, states, grids, pending)
                    self.assertEqual(result['known'], row['known'])
                    goals = {k: v[0] for k, v in targets.items()}
                    if not pending:
                        self.assertEqual(goals, {'tb1': sent[4], 'tb3': sent[5]})
                    elif t < 34_570_000_000:
                        self.assertEqual(goals, {})
                    else:
                        self.assertEqual(t, 34_570_000_000)
                        self.assertEqual(result['candidates'], [0, 2, 0])
                        self.assertEqual(result['frontiers'], 29)
                        self.assertEqual(set(goals), {'tb2'})
                        expected = (-2.625, -1.275) if ex.shared_clearance else sent[6]
                        np.testing.assert_allclose(goals['tb2'], expected, atol=1e-6)
                if t == 34_570_000_000:
                    break
            else:
                self.fail('Missing release-X3 dispatch snapshot')

        original, shared = pair
        m = shared.alloc.map
        np.testing.assert_array_equal(original.alloc.map['cells'], m['cells'])
        old, new = sent[6], goals['tb2']
        self.assertTrue(original.valid('tb2', *old))
        self.assertFalse(shared.valid('tb2', *old))
        self.assertTrue(shared.valid('tb2', *new))
        distances = [nearest_occupied(m['cells'], m['origin'], m['resolution'], p)
                     for p in (old, new)]
        np.testing.assert_allclose(distances, [.316228, .494975], atol=1e-6)
        limit = shared.turn_clearance + m['resolution'] / math.sqrt(2)
        self.assertLess(distances[0], limit)
        self.assertGreater(distances[1], limit)


if __name__ == '__main__':
    unittest.main()
