"""Synthetic hand calculations for EXP-05. No historical receipts or actuators."""
import json
from math import inf, isfinite
import unittest

import numpy as np
from multi_robot_exploration.allocation import KEEP, WAIT
from multi_robot_exploration.joint import choice_to_slot, slot_mask
from .assignment import select_joint, supercover


def fixture(costs, positions=None, *, resolution=.5):
    robots = [dict(id=f'tb{i+1}', state='idle', target=None) for i in range(len(costs))]
    if positions is None:
        positions = [(1.25+2*j, 1.25) for j in range(len(costs[0]))]
    candidates = []
    for robot, row in zip(robots, costs):
        for target, path in zip(positions, row):
            candidates.append(dict(index=len(candidates), robot=robot['id'], position=target,
                                  path_cost_estimate_m=path, remaining_shared_path_m=0.))
    masks = [[c['robot']==r['id'] and isfinite(c['path_cost_estimate_m']) for c in candidates]
             for r in robots]
    return dict(decision_id=11, map_version=23, robots=robots, candidates=candidates,
                map=dict(cells=np.zeros((40, 40), dtype=int), resolution=resolution, origin=(0.,0.)),
                action_mask=masks, candidate_conflicts=(), goal_separation_m=.8,
                joint_assignment_rule='maximum-participation-v1')


class AssignmentTest(unittest.TestCase):
    def choose(self, obs, variant, **parameters):
        action, audit = select_joint(obs, variant, **parameters)
        json.dumps(audit, allow_nan=False)
        self.assertEqual((action.decision_id, action.map_version), (11,23))
        self.assertEqual(action.choices, audit['choices'])
        for i, choice in enumerate(action.choices):
            self.assertTrue(slot_mask(obs, i, action.choices[:i])[choice_to_slot(choice)])
        return audit

    def test_nearest_and_maximum_participation(self):
        a = self.choose(fixture([[1,3], [2,inf]]), 'A1')
        self.assertEqual(a['raw_choices'], (0,2))
        self.assertEqual(a['choices'], (1,2))
        self.assertEqual(a['rows'][0]['reason'], 'maximum_participation')
        self.assertEqual(a['raw_conflicts'][0]['reason'], 'same_cell')
        reverse = self.choose(fixture([[2,inf], [1,3]]), 'A1')
        self.assertEqual(reverse['raw_choices'], (0,2))
        self.assertEqual(reverse['choices'], (0,3))
        self.assertEqual(reverse['rows'][1]['reason'], 'same_cell')
        self.assertEqual(self.choose(fixture([[1], [2]]), 'A1')['choices'], (0,WAIT))

    def test_path_cost_not_euclidean_or_frontier_remainder(self):
        obs = fixture([[7,2,inf]])
        obs['robots'][0]['pose'] = (1.,1.,0.)
        obs['candidates'][1].update(kind='approach', remaining_shared_path_m=30.)
        self.assertEqual(self.choose(obs, 'A1')['raw_choices'], (1,))

    def test_greedy_utility_and_unknown(self):
        obs = fixture([[1,inf,inf], [inf,2,4]], [(1.25,1.25), (2.25,1.25), (7.25,1.25)])
        obs['map']['cells'][2,3] = -1
        a = self.choose(obs, 'A2', radius=4.)
        self.assertEqual(a['raw_choices'], (0,5))
        self.assertEqual(a['solver']['rounds'][0]['utility'], 1.)
        scores = a['solver']['rounds'][1]['scores']
        self.assertAlmostEqual(scores[0]['score'], -.15)
        self.assertAlmostEqual(scores[1]['score'], .2)
        self.assertEqual(a['solver']['unknown_cells'], 1)
        obs['map']['cells'][2,3] = 100
        b = self.choose(obs, 'A2', radius=4.)
        self.assertEqual(b['raw_choices'], (0,4))
        self.assertEqual(b['solver']['blocked_rays'], 1)

    def test_corner_occlusion_and_range(self):
        self.assertEqual(set(supercover((3,3),(2,2))), {(2,2),(2,3),(3,2),(3,3)})
        obs = fixture([[1,inf,inf], [inf,2,8]], [(1.25,1.25),(1.75,1.75),(1.25,5.25)])
        obs['map']['cells'][2,3] = 100
        a = self.choose(obs, 'A2', radius=4.)
        self.assertEqual(a['solver']['blocked_rays'], 1)
        self.assertEqual(a['solver']['rays'], 1)
        scores = a['solver']['rounds'][1]['scores']
        self.assertAlmostEqual(scores[1]['score'], 1.-.2*8)
        self.assertEqual(a['raw_conflicts'][0]['reason'], 'endpoint')
        self.assertEqual(a['choices'], (0,5))

    def test_keep_predecay_can_make_utility_negative(self):
        obs = fixture([[inf], [inf], [1]], [(2.25,1.25)])
        obs['robots'][0].update(state='pending', target=(1.25,1.25))
        obs['robots'][1].update(state='active', target=(3.25,1.25))
        a = self.choose(obs, 'A2', radius=4.)
        self.assertEqual(a['choices'], (KEEP,KEEP,2))
        self.assertEqual(a['solver']['rounds'][0]['utility'], -.5)

    def test_lsap_optimal_and_joint_collision(self):
        obs = fixture([[1,3], [2,100]])
        a = self.choose(obs, 'A3')
        self.assertEqual(a['raw_choices'], (1,2))
        self.assertEqual(a['solver']['path_m'], 5.)
        self.assertGreater(a['solver']['wait_penalty'], 200.)
        obs['candidate_conflicts'] = ((1,2),)
        b = self.choose(obs, 'A3')
        self.assertEqual(b['raw_choices'], (1,2))
        self.assertEqual(b['raw_conflicts'][0]['reason'], 'route')
        self.assertEqual(b['choices'], (0,3))
        self.assertEqual(b['rows'][0]['reason'], 'maximum_participation')
        self.assertTrue(b['retries'])

    def test_lsap_duplicates_private_wait_and_ties(self):
        a = self.choose(fixture([[2,1], [2,1], [inf,inf]], [(1.25,1.25)]*2), 'A3')
        self.assertEqual(len(a['solver']['columns']), 1)
        self.assertEqual(a['solver']['assignment'], [0,2,3])
        self.assertEqual(a['choices'], (1,WAIT,WAIT))
        self.assertEqual(self.choose(fixture([[1,1], [1,1]]), 'A3')['raw_choices'], (0,3))
        self.assertEqual(self.choose(fixture([[1+1e-12,1], [1,1]]), 'A3')['raw_choices'], (1,2))
        b = self.choose(fixture([[3], [1]]), 'A3')
        self.assertEqual(b['raw_choices'], (WAIT,1))
        self.assertEqual(b['choices'], (0,WAIT))
        self.assertEqual(b['rows'][0]['reason'], 'wait_disallowed')

    def test_no_edges_trigger_and_keep(self):
        for variant in ('A1','A2','A3'):
            with self.subTest(variant=variant):
                empty = fixture([[], []])
                self.assertEqual(self.choose(empty, variant)['choices'], (WAIT, WAIT))
                for r in empty['robots']:
                    r.update(state='active', target=(1.25,1.25))
                self.assertEqual(self.choose(empty, variant)['choices'], (KEEP, KEEP))
                obs = fixture([[1,2], [1,2], [1,2]])
                obs['robots'][0].update(state='pending', target=(6.25,1.25))
                obs['trigger'] = 'tb3'
                obs['action_mask'][2][4] = False
                self.assertEqual(self.choose(obs, variant)['choices'], (KEEP, WAIT, 5))


if __name__ == '__main__':
    unittest.main()
