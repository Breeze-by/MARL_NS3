"""Run using ./ros.sh python3 -B -m unittest nav.finish_test. No publishers or Gazebo."""
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from nav.finish import Explorer, FrontierExplorer, NS
from nav.faster_frontier import install


def setUpModule():
    install()


class FinishTest(unittest.TestCase):
    def setUp(self):
        self.now=12*NS
        self.ex=Explorer({i:(i*2.,0.) for i in (1,2,3)})
        self.ex.alloc.history=[dict(robot='tb2',sim=1.,status='succeeded',target=(5.,0.))]
        self.states={i:dict(seq=i,stamp=self.now,ready=True,status='succeeded',fault=None,x=0.,y=0.,
                            waiting=False,blocked=False) for i in (1,2,3)}
        self.grids={i:dict(x=-.6,y=-.6,res=.05,width=24,cells=[0]*576,stamp=self.now) for i in self.states}
        self.log=[]
        self.pending={}
        self.window()

    def window(self,frontiers=0,connected=True):
        for k in range(6):
            self.ex.recent.append(((7+k)*NS,dict(idle_confirmed=True,connected=connected,
                frontiers=frontiers,candidates=[0]*3,map_stamps=[k*NS]*3,
                stationary_poses=[[0.,0.]]*3)))

    def step(self,reason='blocked'):
        with patch.object(FrontierExplorer,'step',return_value=reason):
            return self.ex.step(self.now,self.states,self.grids,self.pending,None,self.log,
                                rotate=lambda i:i+3)

    def test_cancel_needs_new_action(self):
        self.states[1].update(status='canceled',waiting=True)
        self.assertIsNone(self.step())
        self.assertEqual(self.ex.scans,{1:4})
        self.assertIsNone(self.step())
        self.assertEqual(self.ex.scans,{1:4})
        self.states[1].update(seq=4,status='succeeded',waiting=False)
        self.assertIsNone(self.step())
        self.assertFalse(self.ex.scans)
        self.assertFalse(self.ex.recent)
        self.window()
        self.assertEqual(self.step(),'frontiers_exhausted')

    def test_failed_turn(self):
        self.states[1]['status']='aborted'
        self.step()
        self.states[1].update(seq=4,status='rejected')
        self.assertEqual(self.step(),'scan_failed')

    def test_wait_only_when_possible(self):
        self.states[1]['status']='aborted'
        self.grids[1]['cells'][12*24+15]=100
        self.assertEqual(self.step(),'blocked')
        self.assertFalse(self.ex.scans)

    def test_hold_for_temporary_veto(self):
        self.window(frontiers=3)
        self.ex.rescanned=True
        self.ex.taboo={'tb1':[(1.,2.)]}
        self.assertIsNone(self.step())
        self.ex.taboo={}
        self.assertEqual(self.step(),'blocked')

    def test_no_finish_with_disconnected_seed(self):
        self.window(connected=False)
        self.ex.rescanned=True
        self.assertEqual(self.step('frontiers_exhausted'),'blocked')

    def test_no_finish_with_outstanding_goal(self):
        self.pending[1]=1
        self.assertIsNone(self.step())
        self.assertFalse(self.ex.recent)

    def test_no_finish_with_stale_map(self):
        self.grids[2]['stamp']-=2*NS
        self.assertIsNone(self.step())
        self.assertFalse(self.ex.recent)

    def test_no_finish_on_repeated_frame(self):
        for _,r in self.ex.recent:
            r['map_stamps'][1]=5*NS
        self.assertIsNone(self.step())
        self.assertFalse(self.ex.recent)

    def test_deadline_unchanged(self):
        self.assertEqual(self.step('decision_late'),'decision_late')

    def test_closed_receipts(self):
        # Historical data retains the last positions only. Recompute that
        # decision, without inventing the preceding five pose snapshots.
        from nav.finish import can_turn
        base=Path('/media/study/campaign03')
        for task,owner,turn in [('v4-w1',1,False),('v5-w1',3,True),('v5-x2',2,True)]:
            with self.subTest(task=task):
                record=json.loads((base/task/'received.json').read_text())
                starts,states,grids=({int(i):v for i,v in record[k].items()}
                                     for k in ('starts','states','grids'))
                t=json.loads((base/task/'trial.json').read_text())['end']
                row,_,goals=Explorer(starts).compute(t,states,grids,{})
                self.assertTrue(row['idle_confirmed'] and row['connected'])
                self.assertFalse(goals or row['frontiers'])
                self.assertEqual(can_turn(owner,states,grids,starts),turn)
