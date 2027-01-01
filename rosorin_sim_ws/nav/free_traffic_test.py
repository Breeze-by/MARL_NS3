"""Offline geodesic and receipt checks for the free exploration coordinator."""
import json
import unittest

import numpy as np

from nav.free_traffic import Traffic
from nav.traffic import NS


class EarlyTests(unittest.TestCase):
    def setUp(self):
        self.now=10*NS
        # Deliberately vertical, off-origin and with nonconsecutive vehicle IDs.
        self.starts={7:(2.,-3.),15:(2.,3.),21:(6.,2.)}
        self.traffic=Traffic(self.starts)
        self.states={}
        self.pending={}
        self.grids={}
        self.log=[]
        for i,(a,b) in self.starts.items():
            dy={7:4.,15:-4.,21:0.}[i]
            self.states[i]=dict(seq=i,x=0.,y=0.,yaw=0.,status='active' if dy else 'idle',
                                stamp=self.now,ready=True,fault=None,waiting=False,
                                path=[[0.,0.],[0.,dy]],plan_stamp=self.now-100_000_000)
            self.grids[i]=dict(stamp=self.now,res=.05,width=101,x=-2.525,y=-2.525,
                               cells=np.zeros((101,101),dtype=int))
            if dy:
                self.pending[i]=i
                self.log.append([9*NS,i,'sent',i,a,b+dy])

    def step(self):
        self.traffic.observe(self.now,self.states,self.grids,self.pending,self.log)
        return self.traffic.update(self.now,self.states)

    def test_cancel_then_confirm(self):
        self.assertEqual(self.step(),{15:'cancel'})
        self.states[15]['status']='canceled'
        self.pending.pop(15)
        self.assertEqual(self.step(),{})
        p=self.traffic.retreat(15,self.states,self.grids)
        self.assertGreaterEqual(abs(p[0]-2),1.15)
        self.assertEqual(self.log[-1][2],'early_side')
        self.assertIsNone(self.traffic.early)
        json.dumps(self.log,allow_nan=False)

    def test_reject_early_or_wrong_confirmation(self):
        for seq,status in ((15,'active'),(16,'canceled')):
            self.setUp()
            self.assertEqual(self.step(),{15:'cancel'})
            self.states[15].update(status=status,seq=seq)
            self.assertIsNone(self.traffic.retreat(15,self.states,self.grids))

    def test_actual_new_grid_overrides_candidate(self):
        self.assertEqual(self.step(),{15:'cancel'})
        self.states[15]['status']='canceled'
        self.grids[15]['cells'][:]=-1
        self.step()
        self.assertIsNone(self.traffic.retreat(15,self.states,self.grids))
        self.assertEqual(self.log[-1][2],'early_unavailable')

    def test_corridor_and_hidden_space(self):
        for i in (7,15):
            # Same centreline, only a narrow strip known free and no stopping bay.
            self.grids[i]['cells'][:,:41]=-1
            self.grids[i]['cells'][:,60:]=100
        self.assertEqual(self.step(),{})
        self.states[7]['y']=2.25
        self.states[15]['y']=-2.25
        self.assertEqual(self.step(),{7:'wait',15:'wait'})

    def test_stale_or_unbound_plan(self):
        for change in ({'plan_stamp':None},{'plan_stamp':self.now-2*NS},
                       {'plan_stamp':9*NS-1},{'seq':71},{'path':[[0.,0.],[0.,3.5]]}):
            self.setUp()
            self.states[7].update(change)
            self.assertEqual(self.step(),{})

    def test_parallel_or_crossing(self):
        self.states[15]['path']=[[0.,0.],[0.,4.]]
        self.log[-1][-1]=7.
        self.assertEqual(self.step(),{})
        self.states[15]['path']=[[0.,0.],[1.,-2.],[-1.,-2.]]
        self.log[-1][-2:]=[1.,1.]
        self.assertEqual(self.step(),{})

    def test_third_route_prevents_side_move(self):
        self.grids[7]['cells'][:]=-1
        self.states[21].update(status='active',path=[[0.,0.],[0.,1.],[-6.,1.]])
        self.pending[21]=21
        self.log.append([9*NS,21,'sent',21,0.,3.])
        self.assertEqual(self.step(),{})

    def test_no_old_conflict_after_passing(self):
        self.states[7]['y']=3.3
        self.states[15]['y']=-3.3
        self.assertNotIn('cancel',self.step().values())


if __name__=='__main__':
    unittest.main()
