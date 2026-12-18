"""Offline Waffle HQ assembly on retained receipts, without actuation."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from . import audit, hq
import fixed_goal_bootstrap
from diagnose import plain
from headquarters import PolicyTrace
from multi_robot_exploration.allocation import Allocator
from multi_robot_exploration.observations import TASK_ROI
from tools.exp04.replay import iter_snapshots, observe
from tools.exp05.assignment import select_joint
from room_coordination import plain_selector


CASE = Path('local-runs/e05maps/z0')


class WaffleComparison(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.proof = audit.check_exit(CASE)
        cls.snap = next(iter_snapshots(CASE))

    def test_original_driver_and_seeds(self):
        ready = audit.read(CASE.parent/'ready/z0.json')
        audit.check_runtime(CASE, ready, self.proof)
        ready['fixed_seeds']['physics_seed'] += 1
        with self.assertRaises(ValueError):
            audit.check_runtime(CASE, ready, self.proof)

    def test_frontier_and_assignment_combinations(self):
        for frontier in ('F0', 'F1'):
            for variant in ('A0','A1','A2','A3'):
                with self.subTest(frontier=frontier, variant=variant), TemporaryDirectory() as tmp:
                    self.assemble(frontier, variant, Path(tmp))

    def assemble(self, frontier, variant, root):
        config = dict(map='fixture', frontier_variant=frontier, assignment_variant=variant,
                      coordination_variant='C0')
        ready = dict(network=dict(session_id=123), exp02=dict(phase='tb_compare'), exp05_maps=config)
        order = dict(mode='exploration', exp05_maps=config)
        (root/'ready.json').write_text(json.dumps(ready))
        (root/'order.json').write_text(json.dumps(order))
        env = dict(EXP02_READY=str(root/'ready.json'), EXP02_WORKORDER=str(root/'order.json'),
                   BASE26_MAP='fixture', NET01_SESSION_ID='123')
        events = []
        allocator = self.snap.allocator()
        # The snapshot supplies a new class per call with C0 already installed.
        # Start this test before C0 to exercise the real HQ installation order.
        type(allocator).get_observation = Allocator.get_observation
        allocator.emit = events.append
        node = SimpleNamespace(arm='rl', now=lambda: allocator.now, local_maps=self.snap.own,
                               config=dict(task_roi=TASK_ROI), record=events.append)
        loader = Mock()
        node.policy = PolicyTrace(loader, node, root/'policy-trace', 'rl')

        def bootstrap():
            from route_admission import install_allocator
            from plain_selector import install_plain_selector
            install_allocator(type(allocator))
            install_plain_selector(node)
            obs = observe(allocator)
            return obs, node.policy.select(obs)

        with patch.dict(os.environ, env), patch.object(fixed_goal_bootstrap, 'main', bootstrap):
            obs, action = hq.main()
        loader.model.act.assert_not_called()
        self.assertEqual(node.policy.calls, 1)
        stages = [e for e in events if e['kind'] == 'exp04_candidates']
        self.assertEqual(len(stages), int(frontier=='F1'))
        trace = events[-1]
        if stages:
            self.assertEqual(stages[0]['variant'], 'F1')
            self.assertEqual(plain(stages[0]['candidates']), trace['observed_state_and_candidates']['candidates'])
        expected = (plain_selector.select_joint(obs)[0] if variant=='A0' else select_joint(obs,variant)[0])
        self.assertEqual(action, expected)
        if frontier == 'F0' and variant == 'A0':
            self.assertEqual(list(action.choices), self.snap.decision['choices'])
        self.assertEqual(trace['kind'], 'traditional_real_decision')
        self.assertEqual(trace['nn_forward_expected'], 0)
        with np.load(trace['input_npz']) as data:
            self.assertFalse(data['model_output_available'])
            self.assertEqual(data['encoded_inputs'].shape, (701,))
            if frontier == 'F0':
                np.testing.assert_array_equal(data['encoded_inputs'], self.snap.trace['encoded_inputs'])
        proposals, rejected = allocator.apply(obs, action)
        self.assertFalse(rejected)
        self.assertEqual(len(proposals), sum(i>=0 for i in action.choices))
