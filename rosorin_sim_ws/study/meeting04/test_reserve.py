"""Focused geometry and receipt checks for the V4 early-yield experiment."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from study.meeting04 import reserve
from study.campaign03.challenge import MARKS


def state(i,p,q):
    a,b=MARKS[i]
    points=(np.linspace(p,q,81)-[a,b]).tolist()
    return dict(seq=i,status='active',path=points,x=points[0][0],y=points[0][1],
                yaw=0.,plan_stamp=2_000_000_000)


class Checks(unittest.TestCase):
    def setUp(self):
        self.states={1:state(1,(-2,0),(1,0)),3:state(3,(2,0),(-1,0))}

    def test_opposing_only(self):
        self.assertGreater(reserve.overlap(MARKS,self.states,1,3),.8)
        for a,b in [((-1,0),(2,0)),((0,2),(0,-2)),((2,1),(-1,1))]:
            self.states[3]=state(3,a,b)
            self.assertEqual(reserve.overlap(MARKS,self.states,1,3),0.)

    def test_passed_section(self):
        self.states[1]['x']=.95-MARKS[1][0]
        self.assertLess(reserve.overlap(MARKS,self.states,1,3),.8)

    def test_expired_plan_and_wrong_endpoint(self):
        job=SimpleNamespace(exploring=False,attempted=False,initial={1:1,3:3},
            traffic=SimpleNamespace(approved=None,canceling={}),overlap=None,starts=MARKS)
        log=[[1,1,'sent',1,1,0],[1,3,'sent',3,-1,0]]
        with patch.object(reserve,'parking') as choose:
            reserve.Approach.step(job,4_000_000_000,self.states,{}, {},None,log)
            self.states[3]['path'][-1][1]+=.2
            reserve.Approach.step(job,2_100_000_000,self.states,{}, {},None,log)
            choose.assert_not_called()

    def test_no_unobserved_bay_or_crossing_peer(self):
        m=dict(width=160,cells=[0]*160**2,res=.05,x=-4.,y=-4.,stamp=1)
        s={1:state(1,(-2,0),(1,0)),2:state(2,MARKS[2],(-4,-3)),3:state(3,MARKS[3],(-1,0))}
        self.assertIsNotNone(reserve.parking(MARKS,s,{3:m},3,1))
        s[2]=state(2,(3.85,-1.5),(3.85,1.5))
        self.assertIsNone(reserve.parking(MARKS,s,{3:m},3,1))
        s[2]=state(2,MARKS[2],(-4,-3))
        m['cells']=[-1]*160**2
        self.assertIsNone(reserve.parking(MARKS,s,{3:m},3,1))
