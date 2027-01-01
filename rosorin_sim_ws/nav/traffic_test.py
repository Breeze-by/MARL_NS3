"""Offline traffic examples. No ROS, Gazebo, preloaded maps or physical devices."""
import unittest

from nav.traffic import Traffic, NS

T = 10*NS


def car(seq,path,**kw):
    state = dict(seq=seq,status='active',stamp=T,x=0.,y=0.,yaw=0.,waiting=False,path=path)
    state.update(kw)
    return state


class Encounters(unittest.TestCase):
    def setUp(self):
        self.t=Traffic({1:(-1.,0.),2:(0.,-1.)})
        self.s={1:car(1,[[0.,0.],[2.,0.]]),2:car(2,[[0.,0.],[0.,2.]])}

    def tick(self,sec):
        now=T+int(sec*NS)
        for s in self.s.values():
            s['stamp']=now
        return self.t.update(now,self.s)

    def test_crossing_and_true_clearance(self):
        self.assertEqual(self.tick(0),{2:'wait'})
        self.s[2]['waiting']=True
        self.s[1].update(x=1.,status='succeeded')
        self.assertEqual(self.tick(1),{})  # stopped in the intersection
        self.s[1].update(x=2.,status='active')
        self.assertEqual(self.tick(2),{2:'go'})  # stale prefix behind car 1
        self.s[2]['waiting']=False
        self.assertEqual(self.tick(3),{})

    def test_head_on_stall_then_new_plan(self):
        self.t=Traffic({1:(-.75,0.),2:(.75,0.)})
        self.s[2]['path']=[[0,0],[-2,0]]
        self.assertEqual(self.tick(0),{1:'wait',2:'wait'})
        for s in self.s.values(): s['waiting']=True
        self.s[1]['yaw']=.5
        self.assertEqual(self.tick(2.9),{})
        self.assertEqual(self.tick(3),{})
        self.assertEqual(self.tick(5.9),{2:'cancel'})
        self.s[2].update(status='canceled',waiting=False)
        self.assertEqual(self.tick(6),{})
        self.s[2].update(status='active',seq=3,path=[[0,0],[1.,0.]])
        self.assertEqual(self.tick(6.1),{})  # continuing blockage, no old cancel
        self.s[2].update(x=1.,status='succeeded')
        self.assertEqual(self.tick(7),{1:'go'})

    def test_no_premature_cancel(self):
        self.tick(0)
        self.s[2]['waiting']=True
        for i in range(1,8):
            self.s[1]['x']=.06*i
            self.assertEqual(self.tick(i),{})

    def test_missing_replan_does_not_release(self):
        self.assertEqual(self.tick(0),{2:'wait'})
        self.s[2].update(waiting=True,path=[])
        self.assertEqual(self.tick(.1),{})
        self.s[2]['path']=[[0.,0.],[0.,-1.]]
        self.assertEqual(self.tick(.2),{2:'go'})

    def test_three_cycle(self):
        self.t=Traffic({1:(0,0),2:(1.2,0),3:(.6,1.)})
        self.s[2]['path']=[[0,0],[-.6,1.]]
        self.s[3]=car(3,[[0,0],[-.6,-1.]])
        self.assertEqual(self.tick(0),{1:'wait',2:'wait',3:'wait'})
        for s in self.s.values(): s['waiting']=True
        self.assertEqual(self.tick(3),{1:'cancel'})

    def test_stale_peer_and_disjoint_paths(self):
        self.s[2]['path']=[[0,0],[0.,-1.]]
        self.assertEqual(self.tick(0),{})
        self.s[1]['stamp']-=NS
        self.assertEqual(self.t.update(T,self.s),{1:'wait',2:'wait'})

    def test_retreat_requires_history_and_clear_map(self):
        self.t=Traffic({1:(-.75,0.),2:(.75,0.)})
        s=self.s
        for v in s.values():v['status']='idle'
        for j in range(21):
            s[2]['x']=1-j*.05
            self.tick(.25*j)
        grid=dict(stamp=15*NS,res=.05,width=80,x=-2.,y=-2.,cells=[0]*6400)
        self.assertIsNone(self.t.retreat(2,s,{}))
        p=self.t.retreat(2,s,{2:grid})
        self.assertGreater(p[0],1.6)
        self.assertAlmostEqual(p[1],0.)
        grid['cells'][40*80+50]=-1
        self.assertIsNone(self.t.retreat(2,s,{2:grid}))


if __name__=='__main__':
    unittest.main()
