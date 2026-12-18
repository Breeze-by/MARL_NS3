"""Offline native allocator + dynamic passage and queue lifecycle. No simulator."""
from types import SimpleNamespace as Struct
from threading import RLock
from unittest import TestCase
from unittest.mock import Mock
import json

import numpy as np

from multi_robot_exploration.allocation import Allocator, JointAction, WAIT, KEEP, frozen
from .coordinator import Coordinator, poses_fresh, wait_cells
from .geometry import conflict
from .relay import decode
from .solver import solve
from .explore_config import BUDGET

ROUTES = dict(tb1=((-2.,0.),(0.,0.),(2.,0.)),tb2=((0.,-2.),(0.,0.),(0.,2.)))


class Pipeline(TestCase):
    def setUp(self):
        self.records, self.sent, self.permits = [], [], []
        self.now = 25.
        self.grid = np.zeros((120,120),dtype=np.int16)
        allocator = Allocator(emit=self.records.append)
        allocator.update_map(self.grid,.05,(-3.,-3.),25.)
        allocator.navigation_path_budget_m = 23.4
        allocator.initial_route_conflicts = (.442,.55)
        allocator.goal_separation_m = .8
        allocator.idle_body_goal_clearance_m = .8
        allocator.local_navigation_grid = lambda robot,m:self.grid
        allocator.seed_connection = lambda *args,**kwargs:()
        allocator.peer_routing_mask = lambda r,m:self.grid.astype(bool)
        allocator.tick(self.now)
        self.allocator = allocator
        self.node = Struct(allocator=allocator, lock=RLock(), now=lambda:self.now, record=self.records.append,
                           goal_handles={}, request_uuids={}, send_goal=lambda *row:self.sent.append(row),
                           robot_nav_clients={r:Struct(server_is_ready=lambda:True) for r in allocator.robots},
                           halt=Mock())
        startup = Struct(failure=None, contract=dict(first_decision_ns=25*10**9,
                                                   decision_permission_end_ns=140*10**9))
        self.c = Coordinator(self.node,startup,17,'C1',lambda row: self.permits.append(json.loads(json.dumps(row))),lambda *_:True)
        self.c.grids = dict.fromkeys(allocator.robots,self.grid)
        self.c.timer = self.c.permit_timer = Mock()
        self.node.record = self.c.observe_after(self.node.record)
        allocator.emit = self.c.observe_after(allocator.emit)
        allocator.apply = self.c.apply
        self.poses = dict(tb1=(-2.,0.),tb2=(0.,-2.),tb3=(2.5,2.5))
        self.measure(25.,1)

    def measure(self, now, seq, **poses):
        self.now = now
        self.poses.update(poses)
        for r,p in self.poses.items():
            self.allocator.update_robot(r,(*p,0.),now-.01,(0.,0.,0.))
        times = dict.fromkeys(self.poses,now-.01)
        self.node.peer_keepout_state = dict(sequence=seq,poses=self.poses.copy(),ready=True,
            generated_sim=now-.005, odom_stamps=times, correction_stamps=times,
            time_contract='peer-e2e-time-sim-business-v1',odom_receipt_clock_basis='ros-sim-v1')
        self.c.monitor()

    def decide(self, routes=ROUTES):
        a = self.allocator
        a.tick(self.now)
        a.decision_id += 1
        ordered = list(routes)
        candidates = [dict(robot=r,position=route[-1],traditional_eligible=True)
                      for r,route in routes.items()]
        self.c.routes = {(r,path[-1]):(path,True) for r,path in routes.items()}
        choices = tuple(ordered.index(r) if r in ordered else
                        WAIT if robot.state=='idle' else KEEP for r,robot in a.robots.items())
        obs = frozen(dict(decision_id=a.decision_id,map_version=a.map_version,
                      joint_assignment_rule='maximum-participation-v1', trigger=None,halted=False,
                      robots=tuple(dict(id=r,state=s.state,task_token=s.token)
                                   for r,s in a.robots.items()),
                      candidates=candidates,action_mask=tuple(tuple(c['robot']==r for c in candidates)
                                                             for r in a.robots),
                      candidate_conflicts=(), idle_body_positions={}, idle_body_goal_clearance_m=.8))
        return a.apply(obs,JointAction(a.decision_id,a.map_version,choices))

    def events(self,kind):
        return [e for e in self.records if e['kind']=='exp08_'+kind]

    def ack(self, task, kind, *, uuid=None):
        self.node.record(dict(kind='a0_safety_ack',not_dispatched=False,robot=task.robot,
            token=task.token,request_uuid=task.uuid,safety_ack=dict(session_id=17,kind=kind,
                 token=task.token,uuid=uuid or task.uuid,robot=int(task.robot[-1]),registered=True,
                 ok=True,event_observed=True)))

    def accept(self,r):
        t = self.c.resolve(r)
        u = ('a' if r=='tb1' else 'b')*32
        self.node.request_uuids[r,t.token] = u
        self.node.record(dict(kind='rl_actual_nav2_goal_request',robot=r,token=t.token,
            request_uuid=u,sim=self.now,decision_id=self.allocator.decision_id))
        self.ack(t,'request')
        self.node.record(dict(kind='rl_actual_nav2_goal_response',robot=r,token=t.token,
                              request_uuid=u,accepted_uuid=u,accepted=True))
        self.ack(t,'response')
        self.assertTrue(self.allocator.accepted(r,t.token,u))
        self.assertEqual(t.accepted_g,self.now)
        self.assertEqual(decode(next(row for row in reversed(self.permits)
                                     if row['robot']==r),r).nav_uuid,u)

    def finish(self,r,ack=True):
        task = self.c.resolve(r)
        self.node.record(dict(kind='rl_actual_nav2_goal_result',robot=r,token=task.token,
                              request_uuid=task.uuid,raw_status=4))
        self.ack(task,'result',uuid=None if ack else 'x'*32)
        self.allocator.tick(self.now)
        self.assertTrue(self.allocator.finish(r,task.token,'succeeded'))

    def first(self):
        proposals,rejected = self.decide()
        self.assertFalse(rejected)
        self.assertEqual(list(proposals),['tb1'])
        self.assertEqual(self.c.state('tb2').state,'pending')
        self.assertFalse(self.node.request_uuids)
        self.assertEqual(self.events('solve')[0]['changed_robots'],['tb2'])
        self.accept('tb1')
        self.measure(29.,2,tb1=(0.,0.))
        self.assertEqual(len(self.events('entry')),1)

    def test_two_actual_commands_ordered(self):
        self.first()
        self.measure(31.,3,tb1=(2.,0.))
        self.finish('tb1')
        for seq in range(4,7):
            self.measure(31.+(seq-3)/10,seq)
            self.assertEqual(bool(self.sent),seq==6)
        self.assertEqual(self.sent,[('tb2',(0.,2.),1)])
        self.assertEqual(self.events('wait_end')[0]['outcome'],'granted')
        first, second = self.events('grant')
        self.assertEqual(first['lease_id'],second['predecessor_lease_id'])
        self.accept('tb2')
        self.measure(35.,7,tb2=(0.,0.))
        self.measure(39.,8,tb2=(0.,2.))
        self.finish('tb2')
        for seq in range(9,12):
            self.measure(39.+(seq-8)/10,seq)
        self.assertEqual(len(self.events('release')),2)
        self.assertIsNone(self.c.passage)
        json.dumps(self.records,allow_nan=False)

    def test_cbs_reverses_free_order_and_respects_committed(self):
        self.c.variant='C2'
        self.assertEqual(list(self.decide()[0]),['tb2'])
        participants = self.events('solve')[0]['participants']
        for variant in ('C1','C2'):
            participants['tb1']['committed']=True
            self.assertEqual(solve(variant,participants)['order'],['tb1','tb2'])
            self.assertFalse(solve(variant,participants,dict(BUDGET,wall_s=0.))['order'])

    def test_no_duty_without_an_actual_conflict(self):
        routes = dict(tb1=((-2.,0.),(-2.,-1.)), tb2=((0.,-2.),(1.,-2.)))
        proposals,rejected=self.decide(routes)
        self.assertEqual(set(proposals),set(routes))
        self.assertFalse(rejected or self.c.passage or self.events('wait'))
        self.assertEqual({e['disposition'] for e in self.events('intent')},{'dispatch'})

    def test_nonowner_does_not_obtain_lease(self):
        self.first()
        self.measure(31.,3,tb2=(0.,0.))
        self.node.halt.assert_called_once_with('exp08_nonowner_occupancy')
        self.assertFalse(self.sent)

    def test_wrong_ack_never_releases(self):
        self.first()
        self.measure(31.,3,tb1=(2.,0.))
        self.finish('tb1',ack=False)
        for seq in range(4,8):
            self.measure(31.+(seq-3)/10,seq)
        self.assertFalse(self.sent or self.events('release'))

    def test_stale_gap_and_blocked_exit_withdraw(self):
        self.first()
        self.measure(31.,3,tb1=(2.,0.))
        self.finish('tb1')
        self.measure(31.1,4)
        self.measure(31.2,5)
        self.assertFalse(poses_fresh(self.node.peer_keepout_state,31.4))
        self.grid[100,60] = 100
        for seq in range(7,10):
            self.measure(31.+(seq-3)/10,seq)
        self.assertEqual([e['clear_count'] for e in self.events('clear')],[1,2,1,2,3])
        self.assertFalse(self.sent)
        self.assertEqual(self.events('withdrawn')[0]['reason'],'unknown_or_blocked_endpoint')
        self.assertEqual(self.c.state('tb2').last_status,'queued_unsubmitted')

    def test_success_still_occupied_and_stop(self):
        self.first()
        self.finish('tb1')
        for seq in range(3,7):
            self.measure(29.+(seq-2)/10,seq)
        self.assertFalse(self.sent or self.events('release'))
        self.allocator.stop('test')
        self.assertEqual(self.c.state('tb2').state,'idle')
        self.assertEqual(self.events('wait_end')[0]['outcome'],'withdrawn')
        self.assertEqual(self.events('closed')[0]['retained_leases'],[self.c.passage.lease.lease_id])
        self.assertTrue(all(p['action'] is None for p in self.permits[-3:]))

    def test_timeout_without_uuid(self):
        self.first()
        self.measure(61.,3)
        self.assertFalse(self.sent or self.events('release'))
        self.assertTrue(self.c.blocked_by_withdrawal('tb2',(0.,2.)))
        self.assertEqual(self.c.state('tb2').state,'idle')
        self.assertTrue(self.events('withdrawn'))

    def test_commitment_does_not_change_uuid(self):
        self.c.variant='C2'
        self.decide(dict(tb1=ROUTES['tb1']))
        task = self.c.resolve('tb1')
        task.route, task.route_g = ROUTES['tb1'], 25.
        # No lease in the first slot. The second slot finds a conflict
        # against the original acknowledged in-flight action.
        u='a'*32
        self.node.request_uuids['tb1',1] = u
        self.node.record(dict(kind='rl_actual_nav2_goal_request',robot='tb1',token=1,
                              request_uuid=u,sim=25.,decision_id=1))
        self.ack(task,'request')
        self.node.record(dict(kind='rl_actual_nav2_goal_response',robot='tb1',token=1,
                              request_uuid=u,accepted_uuid=u,accepted=True))
        self.ack(task,'response')
        self.assertTrue(self.allocator.accepted('tb1',1,u))
        self.measure(30.,2)
        task.route_g = 29.8
        self.assertEqual(self.decide(dict(tb2=ROUTES['tb2'])), ({},{}))
        self.assertEqual(self.events('solve')[0]['solution']['committed'],['tb1'])
        self.assertEqual(self.events('bind')[0]['uuid'],u)
        self.assertTrue(self.events('grant')[0]['committed'])
        self.assertEqual(self.c.dispatch_choices,(KEEP,0,WAIT))
        self.assertEqual(self.node.request_uuids,{('tb1',1):u})

    def test_recovery_requires_closure_and_free_face(self):
        self.first()
        decisions={'tb1':('dispatch',None)}
        self.c.screen_existing({'tb1':((0.,0.),(2.,0.))},self.node.peer_keepout_state,decisions)
        self.assertEqual(decisions['tb1'][0],'defer')
        self.finish('tb1')
        self.measure(29.1,3)
        self.c.screen_existing({'tb1':((0.,0.),(-2.,0.))},self.node.peer_keepout_state,decisions)
        self.assertEqual(decisions['tb1'][0],'defer')
        self.c.screen_existing({'tb1':((0.,0.),(2.,0.))},self.node.peer_keepout_state,decisions)
        self.assertEqual(decisions['tb1'][0],'continue')
        self.c.passage.lease.continued=True
        self.c.screen_existing({'tb1':((0.,0.),(2.,0.))},self.node.peer_keepout_state,decisions)
        self.assertEqual(decisions['tb1'][0],'defer')

    def test_endpoint_overlap_does_not_fake_a_passage(self):
        event = conflict(((-2.,0.),(0.,0.)),((0.,-2.),(0.,1.)))
        self.assertIsNone(event['bounds'])
        decisions = {'tb1':('dispatch',None),'tb2':('dispatch',None)}
        self.assertIsNone(self.c.schedule(dict(decision_id=1,map_version=1),
            ROUTES,{},None,decisions))
        self.assertTrue(all(v==('defer','common_pose_unavailable') for v in decisions.values()))

    def test_unknown_freshness_does_not_grant(self):
        self.node.peer_keepout_state['generated_sim'] = 24.
        self.assertEqual(self.decide(), ({},{}))
        self.assertEqual(self.c.dispatch_choices,(WAIT,WAIT,WAIT))
        self.assertFalse(self.events('grant'))

    def test_no_unsafe_parking_or_rejected_target_restoration(self):
        self.grid[20,60] = -1
        self.assertEqual(self.decide(),({},{}))
        self.assertEqual(self.events('solve')[0]['rejection'],'waiting_position_not_confirmed_free')
        self.assertFalse(self.events('grant') or self.events('wait'))
        self.assertEqual(self.events('blocked')[0]['reason'],'coordination_defer')

    def test_self_exclusion_is_specific_to_known_occupied_cell(self):
        m = dict(origin=(-3.,-3.),resolution=.05,cells=self.grid.copy())
        m['cells'][20,60] = 100
        p=(0.,-2.)
        self.assertFalse(wait_cells(m,self.grid,p,[])['known'])
        self.assertTrue(wait_cells(m,self.grid,p,[(20,60)])['known'])
        self.grid[20,60]=-1
        self.assertFalse(wait_cells(m,self.grid,p,[(20,60)])['known'])
