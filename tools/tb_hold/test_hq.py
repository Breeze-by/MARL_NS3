"""Run with bash net01/ros-python.sh -m unittest tools.tb_hold.test_hq."""
import inspect
import unittest
from contextlib import ExitStack
from unittest.mock import MagicMock, Mock, patch

from tools.tb_t98 import test_hq_safety as fixtures
from tools.tb_t98 import hq_safety
import candidate_clearance
import headquarters
import nav2_goal_guard
import peer_keepout as peer
import seed_connection_ros as seed
import shared_navigation_map
from .hq import install


class HeldInputs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        for obj, attrs in (
            (hq_safety, ('stale_maps', 'install_active_route_guard')),
            (shared_navigation_map, ('install_hq',)),
            (nav2_goal_guard, ('install_goal_guard',)),
            (candidate_clearance, ('candidate_headquarters',)),
            (seed, ('seed_bridge',)), (peer, ('state_fresh',)),
            (headquarters, ('connect_seed',)),
        ):
            for name in attrs:
                stack.enter_context(patch.object(obj, name, getattr(obj, name)))
        class HQ(headquarters.GZHeadquarters):
            pass
        # The C91 entry embeds just this source in the isolated namespace.
        exec(inspect.getsource(install)+'\ninstall()', {})
        cls.hq = candidate_clearance.candidate_headquarters(HQ, {})

    def setUp(self):
        self.h = fixtures.AdmissionTests()
        self.h.make_node()

    def test_map_and_pose(self):
        h = self.h
        h.a.tick(31.)
        h.node.ledger = MagicMock()
        h.node.decisions = 0
        h.node.config = dict(episode_decisions=23)
        h.node.pose_tf_errors = {}
        h.node.joint_participation = True
        h.node.send_goal = Mock()
        h.node.policy = Mock()
        h.node.policy.select.side_effect = lambda obs: fixtures.select_joint(obs,'A2')[0]
        self.assertTrue(self.hq.allocate_common(h.node)['proposals'])
        obs, = h.node.policy.select.call_args.args
        self.assertEqual(obs['map']['stamp'],25.)
        self.assertEqual({r['pose_stamp'] for r in obs['robots']},{25.})
        h.a.robots['tb1'].stamp = 32.
        self.assertEqual(self.hq.allocate_common(h.node)['state'],'awaiting_fresh_state')
        h.a.robots['tb1'].pose = None
        self.assertEqual(self.hq.allocate_common(h.node)['state'],'awaiting_observation')
        h.node.policy.select.assert_called_once()

    def test_shared_map(self):
        h = self.h
        n = h.node
        n.shared_navigation_map_active = True
        n.shared_navigation_map_topics = {r:f'/{r}/shared_navigation/link_map' for r in h.a.robots}
        n.shared_navigation_maps = dict(n.local_maps)
        h.a.tick(31.)
        self.assertGreaterEqual(h.decide()[1],0)
        self.assertTrue(any(e['kind']=='stale_hq_maps' for e in h.events))
        n.shared_navigation_maps.pop('tb2')
        self.assertEqual(h.decide()[1],fixtures.WAIT)
        h.a.map['stamp'] = 32.
        self.assertEqual(h.decide(),(fixtures.WAIT,)*3)

    def test_route_ownership_and_source_time(self):
        h = self.h
        r = h.a.robots['tb3']
        r.state, r.token, r.uuid, r.target = 'active', 1, 'a3', (3.8,1.55)
        h.node._nav2_goal_guard.requests['tb3'] = dict(token=1,uuid='a3',xy=r.target,frame='map')
        h.node._observe_active_route_goal_accepted(dict(robot='tb3',token=1,uuid='a3'))
        h.a.tick(31.)
        msg = fixtures.NavPath()
        msg.header.frame_id = 'map'
        goal = fixtures.PoseStamped()
        goal.pose.position.x,goal.pose.position.y = r.target
        msg.poses = [goal]
        for stamp in (24,32,25):
            msg.header.stamp.sec = stamp
            h.subs['/tb3/plan'](msg)
            choices = h.decide()
            if stamp==25:
                self.assertGreaterEqual(choices[0],0)
                self.assertEqual(h.node.tf['tb3'].lookup_transform.call_args.args[-1].nanoseconds,25_000_000_000)
            else:
                self.assertEqual(choices,(fixtures.WAIT,fixtures.WAIT,fixtures.KEEP))

    def test_peer(self):
        stamps = dict.fromkeys(peer.ROBOTS,10.)
        state = dict(ready=True,generated_sim=11.,odom_stamps=stamps,correction_stamps=stamps)
        self.assertFalse(peer.state_fresh(state,18.))
        self.assertTrue(peer.state_fresh(state,25.))
        self.assertFalse(peer.state_fresh(dict(state,ready=False),25.))
        self.assertFalse(peer.state_fresh(dict(state,generated_sim=27.),25.))
        self.assertFalse(peer.state_fresh(dict(state,odom_stamps=dict(stamps,tb1=13.)),25.))
