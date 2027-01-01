"""Offline control and experiment on closed SIL receipts. No simulator or truth inputs.
./ros.sh python3 -B -m unittest -v nav.seed_recovery_test
"""
from concurrent.futures import Future
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from nav.faster_frontier import install
from nav.fleet_frontier import merge
from nav.seed_recovery import Explorer, PreviousExplorer, choose


def setUpModule():
    install()


def snapshot(name):
    folder=Path('/media/study/deploy05')/name
    trial=json.loads((folder/'trial.json').read_text())
    data=json.loads((folder/'received.json').read_text())
    assert trial['reason']=='blocked' and trial['events'][-1][3]=='disconnected_seed'
    starts,states,grids=({int(k):v for k,v in data[key].items()} for key in ('starts','states','grids'))
    return trial,starts,states,grids


def replay(cls,name):
    trial,starts,states,grids=snapshot(name)
    decisions=[e for e in trial['events'] if e[2]=='decision'][-6:]
    ex=cls(starts)
    ex.rescanned=True
    # Only the final car reports survived. Keep the original six decisions
    # with their actual poses and source stamps. No invented trail points.
    ex.traffic=SimpleNamespace(history={i:[] for i in states})
    for t,_,_,row,_ in decisions[:-1]:
        ex.recent.append((t,row))
    ex.slot,_,_,row,dt=decisions[-1]
    ex.job=Future()
    ex.job.set_result((row,[],{}))
    log=[]
    pending={}
    before=deepcopy(grids)

    def unexpected(*args):
        raise AssertionError('No other goal or scan expected before real relocation')

    def reposition(i,x,y):
        seq=max(s['seq'] for s in states.values())+1
        pending[i]=seq
        return seq

    result=ex.step(ex.slot+dt,states,grids,pending,unexpected,log,
                   rotate=unexpected,reposition=reposition)
    assert grids==before
    if pending:
        assert ex.step(trial['end'],states,grids,pending,unexpected,log,
                       rotate=unexpected,reposition=unexpected) is None
    return result,pending,log


class RecoveryTest(unittest.TestCase):
    def test_operational_receipts(self):
        for name,i in [('load-x1',1),('edge-w1',3)]:
            trial,starts,states,grids=snapshot(name)
            # Recompute the isolated search on the terminal delivered state.
            row,_,goals=Explorer(starts).compute(trial['end'],states,grids,{})
            self.assertFalse(goals or row['connected'])
            self.assertEqual(row['stages'][f'tb{i}']['free_visited'],1)
            old,pending,log=replay(PreviousExplorer,name)
            self.assertEqual((old,pending,log[-1][3]),('blocked',{},'disconnected_seed'))
            new,pending,log=replay(Explorer,name)
            self.assertIsNone(new)
            self.assertEqual(list(pending),[i])
            self.assertEqual(log[-1][2],'seed_return')
            evidence=log[-1][-1]
            self.assertEqual(evidence['source'],'observed_free')
            self.assertEqual(evidence['votes'][f'tb{i}'],0)
            self.assertGreaterEqual(evidence['shared_free_m'],.35+.05/2**.5)
            print(json.dumps(dict(task=name,original=old,agent=i,proposed_xy=log[-1][4:6],
                                  new='awaiting_real_navigation',**evidence)),flush=True)

    def test_veto(self):
        trial,starts,states,grids=snapshot('edge-w1')
        target,record=choose(3,starts,states,grids,[])
        _,_,origin,res=merge(grids,starts)
        r,c=record['cell']
        # Independent corroboration is mandatory: unknown and occupied both veto.
        for value in (-1,100):
            changed=deepcopy(grids)
            m=changed[1]
            x,y=starts[1]
            row=r-round((m['y']+y-origin[1])/res)
            col=c-round((m['x']+x-origin[0])/res)
            m['cells'][row*m['width']+col]=value
            self.assertIsNone(choose(3,starts,states,changed,[]))
        states[1].update(x=target[0]-starts[1][0],y=target[1]-starts[1][1])
        self.assertIsNone(choose(3,starts,states,grids,[]))
