from dataclasses import replace
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer

from .exploration_certificate import certify
from .exploration_segments import FRAME, Intent, Ownership, Segment
from .follow_path_dispatch import StartBodyWitness
from .follow_path_workorder import build
from .test_follow_path_dispatch import Headquarters, map_grid, set_cell, sim_time


class ExplorationCertificateTest(unittest.TestCase):
    def test_only_pre_door_can_exclude_witnessed_shared_start_cells(self):
        with TemporaryDirectory() as directory:
            node = Headquarters(directory, build())
        witness = StartBodyWitness(node, ('tb1',))
        poses = {r: (*state.pose, state.stamp) for r, state in node.allocator.robots.items()}
        intent = Intent('tb1', 1, 2, 55., 0, 0, (1., .06), None, 'crossing', 1)
        path = (poses['tb1'][:3], (-.3, .06, 0.))
        segment = Segment(Ownership(intent, 1), 'pre_door', path, poses['tb1'][3], 55.)
        cell = (28, 40)
        set_cell(node.shared_navigation_maps['tb1'], cell, 100)
        self.assertIsNone(certify(node, segment, poses, witness=witness)[0])
        node.start_witnesses()
        approved, evidence = certify(node, segment, poses, witness=witness)
        self.assertIsNotNone(approved)
        excluded, = evidence['start_body_exclusion']['excluded_cells']
        self.assertEqual(excluded['cell'], list(cell))
        self.assertEqual(set(excluded['costmap_cells']), {'local', 'global'})
        for phase in ('crossing', 'final'):
            blocked, facts = certify(node, replace(segment, phase=phase), poses, witness=witness)
            self.assertIsNone(blocked)
            self.assertEqual(facts['blocking_source'], 'shared_navigation')
        set_cell(node.local_maps['tb1'], cell, 100)
        self.assertEqual(certify(node, segment, poses, witness=witness)[1]['blocking_source'], 'own_slam')

    def test_source_time_projection_and_original_map_vetoes(self):
        intent = Intent('tb1', 1, 2, 40., 0, 0, (0., 1.6), None, 'crossing', 1)
        segment = Segment(Ownership(intent, 1), 'crossing', ((0., -.8, 1.57), (0., .8, 1.57)), 40., 40.)
        poses = {'tb1': (0., -.8, 1.57, 40.), 'tb2': (2., 0., 0., 40.), 'tb3': (-2., 0., 0., 40.)}
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', FRAME
        transform.header.stamp = sim_time(40.).to_msg()
        transform.transform.translation.x = .2
        transform.transform.rotation.w = 1.
        buffer = Buffer()
        buffer.set_transform(transform, 'fixture')
        own, shared = map_grid(39.), map_grid(39.)
        node = SimpleNamespace(now=lambda: 40., tf={'tb1': buffer}, shared_navigation_map_active=True,
                               shared_navigation_maps={'tb1': shared}, local_maps={'tb1': own},
                               shared_navigation_map_topics={'tb1': '/tb1/shared_navigation/link_map'},
                               allocator=SimpleNamespace(robots={'tb1': SimpleNamespace(pose=poses['tb1'][:3], stamp=40.)}))
        approved, evidence = certify(node, segment, poses)
        self.assertEqual(approved.local_path[0], (.2, -.8, 1.57))
        self.assertEqual(evidence['tf_g'], 40.)

        cell = 40 * 80 + 42
        shared.data[cell] = -1
        blocked, evidence = certify(node, segment, poses)
        self.assertIsNone(blocked)
        self.assertEqual((evidence['blocking_source'], evidence['value']), ('shared_navigation', -1))
        shared.data[cell], own.data[cell] = 0, 100
        self.assertEqual(certify(node, segment, poses)[1]['blocking_source'], 'own_slam')
        no_tf = replace(segment, pose_g=39.9)
        no_tf_poses = dict(poses, tb1=(*poses['tb1'][:3], 39.9))
        self.assertEqual(certify(node, no_tf, no_tf_poses)[1]['reason'], 'map_or_exact_tf_unavailable')
