"""Isolated recovery state machine, no ROS publishers or Gazebo."""
import unittest
from unittest.mock import patch
from nav.early_review import Explorer, NS
from nav.free_traffic import Traffic


class EarlyTest(unittest.TestCase):
    def setUp(self):
        self.starts={1:(0.,0.),2:(4.,0.),3:(0.,4.)}
        self.e=Explorer(self.starts)
        self.addCleanup(self.e.worker.shutdown)
        self.e.traffic=Traffic(self.starts)
        self.pending={2:22}
        self.t=11*NS
        self.states={i:dict(seq=i,status='succeeded',x=0.,y=0.,yaw=0.,stamp=self.t,uuid=str(i),
                            blocked=False,waiting=False,fault=None,ready=True) for i in self.starts}
        self.states[2].update(seq=22,status='active',plan_stamp=self.t,path=[[0.,0.],[1.,0.]])
        self.grids={i:dict(width=40,cells=[0]*1600,res=.05,x=-1.,y=-1.,stamp=self.t) for i in self.starts}
        self.log=[]
        self.e.traffic.observe(self.t,self.states,self.grids,self.pending,self.log)
        self.e.traffic.now=self.t
        self.e.alloc.robots['tb1'].last_status='succeeded'

    def six(self):
        for j in range(6):
            slot=(6+j)*NS
            facts=dict(stamps=[slot]*3,votes={'tb1':0,'tb2':100,'tb3':0})
            probe=dict(car=1,seq=1,uuid='1',cell=(3,3),center=(0.,0.),target=(.4,0.),facts=facts)
            result=self.e.record(slot,dict(seed_probe=probe))
            self.assertEqual(result,j==5)

    def reposition(self,i,x,y):
        self.assertEqual(self.e.early_owner,(i,None))
        self.pending[i]=33
        return 33

    def launch(self):
        self.six()
        self.e.launch_early(self.t,self.states,self.grids,self.pending,self.log,self.reposition)

    def step(self,drain=False):
        return self.e.step(self.t,self.states,self.grids,self.pending,None,self.log,
                           rotate=lambda i:44,reposition=self.reposition,drain=drain)

    def test_blocking_path(self):
        self.states[2]['path']=[[0.,0.],[-4.,0.]]
        self.launch()
        self.assertIsNone(self.e.early_owner)

    def test_stale_path_or_changed_map(self):
        self.states[2]['plan_stamp']-=2*NS
        self.launch()
        self.assertIsNone(self.e.early_owner)
        self.states[2]['plan_stamp']=self.t
        self.grids[3]['stamp']+=1
        self.e.launch_early(self.t,self.states,self.grids,self.pending,self.log,self.reposition)
        self.assertIsNone(self.e.early_owner)

    def test_cancel_owner(self):
        self.launch()
        self.assertEqual(self.e.early_owner,(1,33))
        self.assertIsNone(self.step(drain=True))
        self.assertTrue(self.e.on_cancel(1,33,self.t))
        self.assertIsNone(self.e.early_owner)
        self.assertIsNone(self.e.relocating)
        self.assertIn(1,self.e.attempted)
        self.assertFalse(self.e.scans or self.e.recent)
        self.assertEqual(self.e.alloc.history,[])

    def test_peer_cancel_preempts(self):
        self.launch()
        self.e.issued[2]=22
        car=self.e.alloc.robots['tb2']
        car.state='active'
        car.target=(4.5,.75)
        self.assertIsNone(self.step(drain=True))
        self.assertTrue(self.e.on_cancel(2,22,self.t))
        self.assertEqual(car.last_status,'canceled')
        self.assertEqual(self.e.early_owner,(1,33))

    def test_no_progress_requests_real_cancel(self):
        self.launch()
        self.states[1].update(status='active',seq=33)
        self.t+=12*NS
        self.step()
        self.assertEqual(self.e.traffic.canceling,{1:33})
        self.assertIn(1,self.pending)
        self.assertFalse(self.e.scans)

    def test_needs_new_map_and_then_scan(self):
        self.launch()
        self.states[1].update(status='succeeded',seq=33,x=.4)
        self.step()
        self.assertEqual(self.pending,{2:22})
        self.assertFalse(self.e.scans)
        self.t+=100_000_000
        self.grids[1]['stamp']=self.t
        self.step()
        self.assertEqual(self.e.scans,{1:44})
        self.assertTrue(self.step() is None)
        self.assertFalse(self.e.rescanned)
        self.states[1]['seq']=44
        self.step()
        self.assertTrue(self.e.rescanned)
        self.assertFalse(self.e.recent)

    def test_interrupted_sequence(self):
        self.six()
        previous=self.e.evidence[-1][1]
        self.assertFalse(self.e.record(12*NS,dict(seed_probe=dict(previous,target=(.7,0.)))))
        self.assertEqual(len(self.e.evidence),1)
        self.assertFalse(self.e.record(13*NS,{}))
        self.assertFalse(self.e.evidence)
