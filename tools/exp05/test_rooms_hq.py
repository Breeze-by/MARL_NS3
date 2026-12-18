"""Humble assembly check on retained r07 G40 receipts. No ROS sends or sealing."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from . import rooms_hq
from candidate_clearance import candidate_costmap_scope
from headquarters import PolicyTrace
from multi_robot_exploration.joint import choice_to_slot, slot_mask
from multi_robot_exploration.observations import TASK_ROI
from tools.exp03.exploration_nav_lease import NavLeaseCoordinator
from tools.exp03.exploration_segments import capture_intents
from tools.exp03.exploration_shadow import observe_routes
from tools.exp04.replay import iter_snapshots


CASE = Path('local-runs/e03fix/r07')


@unittest.skipUnless((CASE / 'bag').is_dir(), 'requires original r07 receipts')
class RoomsSelectorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.snap = next(s for s in iter_snapshots(CASE) if s.decision['decision_id'] == 4)

    def test_installer_trace_and_reservation(self):
        expected = {
            'A1': ((2, -1, 12), (2, -1, 10), 'same_cell'),
            'A2': ((2, -1, 10), (2, -1, 10), None),
            'A3': ((3, -1, 12), (0, -1, 12), 'route')}
        for variant, (raw, choices, conflict) in expected.items():
            with self.subTest(variant=variant), TemporaryDirectory() as tmp:
                events = []
                allocator = self.snap.allocator()
                with candidate_costmap_scope(.25):
                    observation, routes = observe_routes(allocator, capture_local_routes=True)
                observation = dict(observation, joint_assignment_rule='maximum-participation-v1')
                self.assertEqual(observation['sim_stamp'], 40.)
                node = SimpleNamespace(arm='rl', now=lambda: 40., local_maps=self.snap.own,
                                       config=dict(task_roi=TASK_ROI), record=events.append)
                loader = Mock()
                node.policy = PolicyTrace(loader, node, Path(tmp)/'policy-trace', 'rl')
                config = dict(assignment_variant=variant, execution='nav_lease', local_transit=True)

                def bootstrap():
                    # Same late import as fixed_goal_bootstrap.main.
                    from plain_selector import install_plain_selector
                    install_plain_selector(node)
                    return node.policy.select(observation)

                with patch.object(rooms_hq, 'case_config', return_value=(CASE, 123, config)), \
                     patch.object(rooms_hq.rooms_hq, 'main', bootstrap):
                    action = rooms_hq.main()

                loader.model.act.assert_not_called()
                self.assertEqual(node.policy.calls, 1)
                self.assertEqual([e['kind'] for e in events], [
                    'exp05_selector_applied', 'exp05_selector_action', 'traditional_real_decision'])
                _, audit, trace = events
                self.assertEqual((audit['variant'], audit['session_id']), (variant, 123))
                self.assertEqual((audit['decision_id'], audit['map_version']),
                                 (4, observation['map_version']))
                self.assertEqual(audit['raw_choices'], raw)
                self.assertEqual([p['reason'] for p in audit['raw_conflicts']], [conflict] if conflict else [])
                self.assertEqual(audit['choices'], choices)
                self.assertEqual(trace['choices'], action.choices)
                self.assertEqual(action.choices, choices)
                with np.load(trace['input_npz']) as payload:
                    np.testing.assert_array_equal(payload['encoded_inputs'], self.snap.trace['encoded_inputs'])
                    self.assertFalse(payload['model_output_available'])
                    for i, c in enumerate(choices):
                        mask = slot_mask(observation, i, choices[:i])
                        self.assertTrue(mask[choice_to_slot(c)])
                        np.testing.assert_array_equal(payload['conditional_masks'][i], mask)

                # Exercise the real H1.1 slot binding and a deferred third robot.
                intents = capture_intents(observation, action, routes)
                self.assertTrue(intents[0].route)
                self.assertTrue(intents[2].route)
                view, dispatched = NavLeaseCoordinator._dispatch_view(
                    observation, action, {'tb1':'navigate_to_pose', 'tb3':'defer'})
                self.assertEqual(dispatched.choices, (choices[0], -1, -2))
                proposals, rejects = allocator.apply(view, dispatched)
                self.assertEqual(rejects, {})
                self.assertEqual(set(proposals), {'tb1'})
                target, token = proposals['tb1']
                self.assertEqual(target, intents[0].target)
                self.assertTrue(allocator.accepted('tb1', token, 'fixture-uuid'))
                self.assertEqual(allocator.robots['tb1'].uuid, 'fixture-uuid')
                self.assertEqual(allocator.robots['tb2'].uuid, observation['robots'][1]['action_uuid'])


if __name__ == '__main__':
    unittest.main()
