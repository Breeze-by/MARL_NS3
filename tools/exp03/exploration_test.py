"""Offline tests for the F0 resource-admission seam and its execution limit."""

from pathlib import Path
from threading import RLock
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from active_route_guard import install_active_route_guard
from candidate_clearance import candidate_costmap_scope
from geometry_msgs.msg import PoseStamped, TransformStamped
from multi_robot_exploration.allocation import Allocator, JointAction, KEEP, WAIT
from nav_msgs.msg import Path as NavPath
from plain_selector import select_joint
from rclpy.time import Time
from route_admission import install_allocator
from tf2_ros import Buffer

from .exploration_shadow import classify_route, observe_routes, occupants_from_common_poses, shadow_admission


class ExplorationResourceTest(unittest.TestCase):
    def detour_allocator(self):
        class FixtureAllocator(Allocator):
            pass

        install_allocator(FixtureAllocator)
        # A wall separates start and frontier on the west side. The shortest
        # legal grid path has to go around the wall via the S01-sized resource.
        resolution, size = .05, 81
        origin = (-size * resolution / 2,) * 2
        axis = np.arange(size) * resolution + origin[0] + resolution/2
        ys, xs = np.meshgrid(axis, axis, indexing='ij')
        cells = np.zeros((size, size), dtype='int8')
        cells[(np.abs(xs) > 1.99) | (ys < -1.9) | (ys > 1.35)] = 100
        cells[(ys > 1.35) & (xs < -.85) & (xs > -1.9)] = -1
        cells[(np.abs(ys) <= .11) & (xs < -.35)] = 100
        allocator = FixtureAllocator(candidate_mode='rl04_approach_v2',
                                     local_navigation_grid=lambda robot, common: cells,
                                     navigation_path_budget_m=10., navigation_goal_tolerance_m=.25)
        allocator.room_coordination_active = lambda: True
        allocator.initial_route_conflicts = (.45, .55)
        allocator.update_map(cells, resolution, origin, 25.)
        allocator.tick(25.)
        for robot, pose in zip(allocator.robots, ((-1.5, -1.1), (1.5, 1.1), (1.5, -1.)), strict=True):
            allocator.update_robot(robot, pose, 25., (0., 0., 0.))
        return allocator

    def test_capture_full_f0_detour_without_changing_candidates(self):
        allocator = self.detour_allocator()

        with candidate_costmap_scope(.25):
            baseline = allocator.get_observation()
            observed, routes = observe_routes(allocator)
        for key in ('robots', 'candidates', 'action_mask', 'candidate_conflicts', 'map_version'):
            self.assertEqual(baseline[key], observed[key])
        self.assertEqual(select_joint(baseline)[0].choices, select_joint(observed)[0].choices)
        index = next(c['index'] for c in observed['candidates'] if c['robot'] == 'tb1')
        path = routes[index]
        self.assertEqual(path[0], (-1.5, -1.1))
        self.assertEqual(path[-1], observed['candidates'][index]['position'])
        self.assertGreater(len(path), 30)
        self.assertEqual(classify_route((path[0], path[-1])), 'clear')
        self.assertEqual(classify_route(path), 'touches')

        allocator.history.append(dict(status='succeeded'))
        allocator.room_coordination_active = lambda: False
        with candidate_costmap_scope(.25):
            observed, routes = observe_routes(allocator)
        self.assertTrue(observed['candidates'])
        self.assertTrue(all(route is None for route in routes))

    def test_opt_in_local_routes_preserve_compiled_f0_c0_and_native_veto(self):
        allocator = self.detour_allocator()
        allocator.history.append(dict(status='succeeded'))
        callbacks, events = {}, []
        now = Time(seconds=25)
        node = SimpleNamespace(allocator=allocator, lock=RLock(), record=events.append, now=lambda: 25.,
                               get_clock=lambda: SimpleNamespace(now=lambda: now), subscriptions_kept=[],
                               create_subscription=lambda _, topic, cb, depth: callbacks.setdefault(topic, cb),
                               shared_navigation_map_active=False, tf={'tb2': Buffer()},
                               _nav2_goal_guard=SimpleNamespace(requests={}))
        allocator.room_coordination_active = lambda: node.shared_navigation_map_active
        install_active_route_guard(node, .25)
        factory = allocator.active_route_guard

        def compare():
            # Reuse the same decision id and map for a full observation comparison.
            with candidate_costmap_scope(.25):
                decision = allocator.decision_id
                baseline = allocator.get_observation()
                allocator.decision_id = decision
                observed, routes = observe_routes(allocator, capture_local_routes=True)
            self.assertIs(allocator.active_route_guard, factory)
            self.assertEqual(baseline, observed)
            self.assertEqual(baseline['action_mask'], observed['action_mask'])
            self.assertEqual(select_joint(baseline), select_joint(observed))
            idx = next(c['index'] for c in observed['candidates'] if c['robot'] == 'tb1')
            self.assertGreater(len(routes[idx]), 30)
            self.assertEqual(classify_route(routes[idx]), 'touches')
            return observed['action_mask'][0][idx]

        self.assertTrue(compare())  # Before shared-map activation.
        node.shared_navigation_map_active = True
        for name in ('tb2', 'tb3'):
            state = allocator.robots[name]
            state.state, state.token, state.uuid, state.started = 'active', 1, name, 24.
            state.target = (-1.5, -1.1) if name == 'tb2' else (1., -1.)
        self.assertTrue(compare())  # One idle robot, no attributable peer plan.

        # Provide a source-stamped, accepted peer plan through tb1's start.
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'merge_map', 'map'
        transform.transform.rotation.w = 1.
        node.tf['tb2'].set_transform_static(transform, 'test')
        node._nav2_goal_guard.requests['tb2'] = dict(token=1, uuid='tb2', frame='map', xy=(-1.5, -1.1))
        node._observe_active_route_goal_accepted(dict(robot='tb2', token=1, uuid='tb2'))
        plan = NavPath()
        plan.header.frame_id, plan.header.stamp = 'map', now.to_msg()
        for x, y in ((1.5, 1.1), (-1.5, -1.1)):
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = x, y
            plan.poses.append(pose)
        callbacks['/tb2/plan'](plan)
        self.assertFalse(compare())
        vetoes = [e for e in events if e['kind'] == 'active_route_guard_candidate' and not e['admitted']]
        self.assertGreaterEqual(len(vetoes), 2)

    def test_two_crossings_use_valid_wait_and_keep_without_retargeting(self):
        allocator = Allocator()
        active = allocator.robots['tb3']
        active.state, active.token, active.uuid, active.target = 'active', 4, 'original-uuid', (2., 2.)
        candidates = (dict(robot='tb1', position=(1.2, 0.)),
                      dict(robot='tb2', position=(0., 1.2)),
                      dict(robot='tb2', position=(1.8, -1.7)))
        observation = dict(decision_id=0, map_version=0, trigger=None, halted=False,
                           robots=tuple(dict(id=r.name, state=r.state, task_token=r.token)
                                        for r in allocator.robots.values()),
                           candidates=candidates, candidate_conflicts=(),
                           action_mask=((True, False, False), (False, True, True), (False, False, False)),
                           joint_assignment_rule='maximum-participation-v1')
        intent = JointAction(0, 0, (0, 1, KEEP))
        with self.assertRaisesRegex(ValueError, 'conditional mask'):
            allocator.apply(observation, JointAction(0, 0, (0, WAIT, KEEP)))
        routes = (((-1.2, 0.), (1.2, 0.)), ((0., -1.2), (0., 1.2)), ((0., -1.2), (1.8, -1.7)))
        result = shadow_admission(observation, intent, routes, frozenset())
        self.assertEqual(result.action.choices, (0, WAIT, KEEP))
        self.assertEqual(result.events[1]['reason'], 'resource_held')
        self.assertEqual(result.events[1]['full_local_route'], routes[1])
        self.assertTrue(observation['action_mask'][1][2])
        proposals, rejected = allocator.apply(result.observation, result.action)
        self.assertFalse(rejected)
        self.assertEqual(proposals, {'tb1': ((1.2, 0.), 1)})
        self.assertEqual(allocator.robots['tb2'].token, 0)
        self.assertEqual((active.token, active.uuid), (4, 'original-uuid'))

    def test_parked_footprint_and_unknown_occupancy_defer_crossers(self):
        at_gate = occupants_from_common_poses({'tb3': (.59, 0.)})
        self.assertEqual(at_gate, {'tb3'})
        observation = dict(decision_id=1, map_version=1, halted=False,
                           robots=(dict(id='tb1', state='idle'),),
                           candidates=(dict(robot='tb1', position=(1., 0.)),), action_mask=((True,),))
        action = JointAction(1, 1, (0,))
        route = (((-1., 0.), (1., 0.)),)
        for poses, reason in ((at_gate, 'nonowner_estimated_occupancy'), (None, 'common_occupancy_unknown')):
            decision = shadow_admission(observation, action, route, poses)
            self.assertEqual(decision.action.choices, (WAIT,))
            self.assertEqual(decision.events[0]['reason'], reason)
        self.assertEqual(shadow_admission(observation, action, (None,), at_gate).events[0]['reason'],
                         'local_route_unavailable')

    def test_same_requested_endpoint_can_switch_resource_class_in_native_tree(self):
        tree = ET.parse(Path(__file__).resolve().parents[2] / 'net01/config/NAVIGATE_TO_POSE_CONTEXT_BACKUP_V2.xml')
        self.assertEqual(tree.find('.//RateController').get('hz'), '1.0')
        self.assertEqual(tree.find('.//ComputePathToPose').get('path'), tree.find('.//FollowPath').get('path'))
        self.assertGreaterEqual(float(tree.find('.//BackUp').get('backup_dist')), .30)
        # Both paths are legal inputs of the same endpoint-only request. The
        # successor can reach a held resource before any later HQ decision.
        start, goal = (-1.1, -1.1), (1.1, -1.1)
        self.assertEqual(classify_route((start, goal)), 'clear')
        self.assertEqual(classify_route((start, (0., 0.), goal)), 'touches')


if __name__ == '__main__':
    unittest.main()
