"""Offline opt-in HQ/relay assembly. No ROS node, Gazebo or physical dispatch."""
from contextlib import nullcontext
import json
import os
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace as State
import unittest
from unittest.mock import Mock, patch

import numpy as np

from . import hq, explore_config as cfg, relay, explore_launch
import active_route_guard
import exploration_controller_bootstrap
import fixed_startup
import shared_navigation_map
from candidate_clearance import install_candidate_clearance, VERSION as CLEARANCE
from execution_profile import WALL_TRANSPORT_PROFILE_ID
from headquarters import GZHeadquarters, PolicyTrace
from multi_robot_exploration.allocation import Allocator
from multi_robot_exploration.observations import TASK_ROI
from tools.tb_compare import hq as original


class DryHQ(unittest.TestCase):
    def fixture(self, root, variant, assignment):
        folder = root/'local-runs'/'offline'
        folder.mkdir(parents=True)
        config = dict(frontier_variant='F1',assignment_variant=assignment,coordination_variant=variant,
                      reference='h',map='offline',scene_id='offline')
        arm = dict(id='waffle-coordination-v1',solver_budget=cfg.BUDGET,coordination_revision=cfg.VERSION)
        order = dict(scenario_id='offline',mode='exploration',goals=[],exp05_maps=config,exp08=arm)
        ready = dict(exp05_maps=config,exp08=arm,network=dict(session_id=28,direct_reference=True,
                     mode='A',ros_delay=dict(condition='A0')),coordination_variant=dict(
                     hq_bootstrap=cfg.HQ,localization_launcher=cfg.LAUNCHER),
                     case_relative_phase='local-runs/offline',authorized_net01_execution=True,
                     authorized_gz01_execution=True,execution_authorized=True,
                     exp02=dict(phase='tb_compare',workorder='local-runs/offline/order.json'))
        (folder/'order.json').write_text(json.dumps(order))
        (folder/'ready.json').write_text(json.dumps(ready))
        return dict(EXP02_READY=str(folder/'ready.json'),EXP02_WORKORDER=str(folder/'order.json'),
                    BASE26_MAP='offline',BASE26_SELECTION='plain',BASE01_RUN_DIR=str(folder),
                    NET01_TIME_CONTROL='1',NET01_DIRECT_REFERENCE='1',ROS_DOMAIN_ID='92',
                    NET01_MODE='A',NET01_ROS_DELAY_WALL_MS='0',NET01_SESSION_ID='28',
                    NET01_NAVIGATION_SHARED_MAP_REVISION=shared_navigation_map.ACTIVE_ROUTE_VERSION,
                    NET01_NAVIGATION_SEED_ROUTE_REVISION=shared_navigation_map.SEED_ROUTE_VERSION,
                    NET01_EXECUTION_PROFILE=WALL_TRANSPORT_PROFILE_ID,
                    NET01_NAVIGATION_PLANNER_REVISION='smac2d-floor-planner-v4')

    def run_arm(self, variant, assignment, *, empty=False):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            env = self.fixture(root,variant,assignment)
            rows = []
            def offline_controller():
                # The same install order as candidate_headquarters,
                # SharedNavigationHeadquarters and traced_headquarters.
                grid = np.zeros((98,180),dtype=np.int16)
                if not empty:
                    for column in (30,90,150):
                        grid[85,column] = -1
                node = State(now=lambda:25., record=rows.append, subscriptions_kept=[],
                    lock=threading.RLock(), send_goal=Mock(), timer=Mock(), create_timer=Mock(),
                    create_publisher=Mock(), create_subscription=Mock(), local_maps={},
                    peer_keepout_state=None, request_uuids={}, goal_handles={}, decisions=0,
                    events=State(name=str(root/'events')),dispatch_requested_cancels=Mock(),
                    ledger=State(add=Mock(),call=lambda _:nullcontext()), arm='rl',
                    joint_participation=True, config=dict(task_roi=TASK_ROI,episode_decisions=130))
                node.policy = PolicyTrace(Mock(),node,root/'trace','rl')
                a = Allocator(candidate_mode='rl04_approach_v2',emit=node.record,
                              local_navigation_grid=lambda robot,m:grid, navigation_path_budget_m=23.4)
                node.allocator = a
                a.initial_route_conflicts=(.442,.55)
                a.goal_separation_m=.8
                a.idle_body_goal_clearance_m=.8
                a.self_body_route_exclusion = a.planner_goal_admissibility = True
                a.update_map(grid,.05,(-4.5,-2.5),24.8)
                for i,r in enumerate(a.robots):
                    a.update_robot(r,(-3.+i*3,-1.,0.),24.99,(0.,0.,0.))
                install_candidate_clearance(node,dict(id=CLEARANCE,map_resolution_m=.05,
                                             nav2_robot_radius_m=dict.fromkeys(a.robots,.25)))
                shared_navigation_map.install_hq(node,shared_navigation_map.ACTIVE_ROUTE_VERSION)
                active_route_guard.install_active_route_guard(node,.5)
                node.get_clock = lambda:State(now=lambda:State(nanoseconds=25_000_000_000))
                fixed_startup.install_startup_gate(node,dict(id='offline',native_step_quantum_ns=10000000,
                    startup_contract=dict(id='test',first_decision_ns=25000000000,
                      decision_permission_end_ns=140000000000,autonomy_epoch_ns=20000000000,
                      decision_period_ns=5000000000)))
                chosen=GZHeadquarters.allocate_common(node)
                self.assertEqual(chosen['state'],'applied')
                self.assertEqual(len(chosen['proposals']),0 if empty else 3)
                self.assertEqual(len(node._fixed_startup_gate.submissions),0 if empty else 3)
                a.stop('offline_end')
                return chosen
            with (patch.object(cfg,'ROOT',root),patch.dict(os.environ,env),
                    patch.object(exploration_controller_bootstrap,'main',offline_controller)):
                (original if variant=='C0' else hq).main()
                with np.load(root/'trace/0001.npz') as saved:
                    self.assertFalse(saved['model_output_available'])
                    masks = saved['conditional_masks']
            by_kind = {e['kind']:e for e in rows}
            if variant!='C0':
                self.assertEqual(by_kind['exp08_installed']['revision'],cfg.VERSION)
                self.assertEqual(by_kind['exp08_closed']['retained_leases'],[])
                self.assertNotIn('exp08_solve',by_kind)
                self.assertEqual(by_kind['rl_joint_action']['dispatch_choices'],
                                 by_kind['rl_joint_action']['choices'])
                if empty:
                    self.assertEqual(by_kind['exp08_blocked']['reason'],'no_legal_choice')
                else:
                    self.assertEqual(len([e for e in rows if e['kind']=='exp08_intent' and
                                          e['disposition']=='dispatch' and e['route']]),3)
            return by_kind['exp04_candidates']['candidates'],by_kind['rl_joint_action']['choices'],masks

    def test_real_installer_with_unchanged_no_conflict_action(self):
        for assignment in ('A1','A2'):
            expected=self.run_arm('C0',assignment)
            for variant in ('C1','C2'):
                with self.subTest(variant=variant,assignment=assignment):
                    result=self.run_arm(variant,assignment)
                    self.assertEqual(expected[:2],result[:2])
                    np.testing.assert_array_equal(expected[2],result[2])

    def test_no_route_no_synthetic_retreat(self):
        self.run_arm('C1','A2',empty=True)

    def test_launcher_and_local_plan_tf(self):
        from nav_msgs.msg import Path as NavPath
        from geometry_msgs.msg import PoseStamped, TransformStamped
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            env = self.fixture(root,'C2','A2')
            with (patch.object(cfg,'ROOT',root),patch.object(explore_launch.base,'launch_setup',return_value=[])):
                actions = explore_launch.launch_setup(State(environment=env))
                self.assertEqual(len(actions),8)
                launch = json.loads((root/'local-runs/offline/exp08-launch.json').read_text())
                self.assertEqual(len(launch['remaps']),6)
                self.assertEqual(launch['coordination_variant'],'C2')
                with self.assertRaises(ValueError):
                    cfg.case_config(dict(env,NET01_SESSION_ID='29'))

        subscriptions = {}
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        tf.transform.translation.x = 2.
        listener = Mock()
        listener.lookup_transform.return_value=tf
        node = State(states={r:relay.DriveState() for r in relay.ROBOTS},
                     create_subscription=lambda _,topic,cb,n: subscriptions.setdefault(topic,cb),
                     for_robot=lambda cb,r:lambda m,i:cb(r,m,i), source=lambda *_:True,
                     recheck=Mock(),permitted=Mock(),decision=Mock(),tf={'tb1':listener})
        with patch.object(relay,'_original_executor',return_value=Mock()):
            relay.executor_factory().add_node(node)
        msg = NavPath()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 35
        p=PoseStamped()
        p.pose.position.y=1.
        msg.poses=[p]
        subscriptions['/tb1/plan'](msg,None)
        self.assertEqual(node.states['tb1'].plan,(35.,[(2.,1.)]))
        msg.header.frame_id='unexpected_frame'
        subscriptions['/tb1/plan'](msg,None)
        self.assertIsNone(node.states['tb1'].plan)
