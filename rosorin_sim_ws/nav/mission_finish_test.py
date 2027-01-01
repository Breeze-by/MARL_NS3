"""Offline only. Use the archived decision poses and the last maps actually delivered."""
import json
import gzip
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from nav.fleet_frontier import merge
from nav.mission_finish import Explorer,all_frontiers,clear
from nav.traffic import NS

ROOT=Path('/media/study/deploy05')


def replay(name):
    path=ROOT/name
    trial=json.loads((path/'trial.json').read_text())
    order=json.loads((path/'order.json').read_text())
    starts={int(k):xy for k,xy in order['starts'].items()}
    with gzip.open(path/'maps.jsonl.gz','rt') as stream:
        records=iter(stream)
        record=next(records,None)
        grids={}
        for e in trial['events']:
            if e[2]!='decision':
                continue
            t,_,_,row,elapsed=e
            stamps=row['map_stamps']
            while record:
                # Use the recorded snapshot stamps to avoid same-G ambiguity.
                ts,i,msg=json.loads(record)
                if ts>t or (ts==t and msg['stamp']>stamps[i-1]):
                    break
                msg['cells']=np.asarray(msg['cells'],np.int16)
                grids[i]=msg
                record=next(records,None)
            if [grids[i]['stamp'] for i in (1,2,3)]!=stamps:
                raise ValueError((name,t,'inconsistent received snapshot'))
            grid,local,origin,res=merge(grids,starts)
            r,c=np.ogrid[:grid.shape[0],:grid.shape[1]]
            poses={}
            for i,(x,y) in enumerate(row['stationary_poses'],1):
                x+=starts[i][0]
                y+=starts[i][1]
                poses[i]=x,y
                mask=((c+.5)*res+origin[0]-x)**2+((r+.5)*res+origin[1]-y)**2<.18**2
                grid[mask&(local[f'tb{i}']==0)]=0
            if row['known']!=int((grid>=0).sum()):
                raise ValueError((name,t,'different map'))
            result=all_frontiers(grid,origin,res,poses)
            yield t,row,result


def report(name):
    series=list(replay(name))
    eligible=[]
    empty=[]
    for t,row,evidence in series:
        if clear(evidence) and all(k<0 for k in row['choices']) and -1 in row['choices']:
            if empty and t-empty[-1][0]>=2*NS:
                empty=[]
            if not empty or all(a<b for a,b in zip(empty[-1][1],row['map_stamps'])):
                empty.append((t,row['map_stamps']))
            if len(empty)>=3 and t-empty[-3][0]>=2*NS:
                eligible.append(t)
        else:
            empty=[]
    print(name,len(series),'possible_review_s',eligible[0]/NS if eligible else None,'opportunities',len(eligible),
          'end',series[-1][2] if series else None,flush=True)


def compare_goals():
    from nav.fleet_frontier_test import inputs
    from nav.faster_frontier import install
    from nav.mission_finish import Explorer,SeedExplorer
    install()
    for task in ('tbrx3101','tbrx3104','tbrx3105'):
        for case,t,starts,states,grids in inputs(task):
            for s in states.values():
                s.update(ready=True,fault=None)
            counts=[]
            for cls in (SeedExplorer,Explorer):
                row,_,goals=cls(starts).compute(t,states,grids,{})
                counts.append((row['frontiers'],sum(row['candidates']),len(goals)))
            assert counts[0][0]==counts[1][0]
            print(case,t/NS,*counts,flush=True)

class ReviewTest(unittest.TestCase):
    def setUp(self):
        self.starts={1:(-2.,0.),2:(0.,0.),3:(2.,0.)}
        self.states={i:dict(x=0.,y=0.,yaw=0.,fault=None,waiting=False,blocked=False,ready=True,
                            stamp=0,status='active',seq=i,uuid=str(i)) for i in self.starts}
        self.grids={i:dict(stamp=0,x=-4.-x,y=-4.,res=.05,width=160,cells=[0]*25600)
                    for i,(x,_) in self.starts.items()}
        self.e=Explorer(self.starts)
        self.pending={1:1,2:2,3:3}
        self.e.issued=self.pending.copy()
        for i in self.starts:
            r=self.e.alloc.robots[f'tb{i}']
            r.state='active'
            r.uuid=str(i)
            r.token=1
            r.started=1.
            r.target=(self.starts[i][0],1.5)
        self.e.alloc.history=[dict(status='succeeded',target=(-1.,2.),robot='tb1',sim=0.)]

    def sample(self,t,update=True):
        for i in self.starts:
            self.states[i]['stamp']=t
            if update:
                self.grids[i]['stamp']=t
        return self.e.compute(t,self.states,self.grids,self.pending)[0]

    def test_cancel_is_not_completion(self):
        for j in (2,3,4):
            row=self.sample(j*NS)
            self.assertTrue(clear(row['team_search']))
        i=self.e.obsolete(4*NS,self.states,self.grids,self.pending)
        self.assertIn(i,self.pending)
        self.assertTrue(self.e.on_cancel(i,self.pending.pop(i),4*NS))
        self.states[i]['status']='canceled'
        log=[]
        reason=self.e.step(4*NS,self.states,self.grids,self.pending,None,log,rotate=lambda _:7)
        self.assertIsNone(reason)
        self.assertEqual(self.e.scans,{i:7})
        self.assertEqual(self.e.alloc.robots[f'tb{i}'].last_status,'canceled')

    def test_requires_real_prior_success_and_live_uuid(self):
        self.e.alloc.history.clear()
        for j in (2,3,4):
            self.sample(j*NS)
        self.assertIsNone(self.e.obsolete(4*NS,self.states,self.grids,self.pending))
        self.e.alloc.history.append(dict(status='succeeded'))
        for s in self.states.values():
            s['uuid']='other'
        self.assertIsNone(self.e.obsolete(4*NS,self.states,self.grids,self.pending))

    def test_active_frontier_never_means_empty(self):
        for grid in self.grids.values():
            grid['cells'][-1600:]=[-1]*1600
        for j in (2,3,4):
            row=self.sample(j*NS)
            self.assertEqual(row['frontiers'],0)
            self.assertFalse(clear(row['team_search']))
        self.assertIsNone(self.e.obsolete(4*NS,self.states,self.grids,self.pending))

    def test_isolated_seed_rejected(self):
        for m in self.grids.values():
            m['cells'][80*160+84]=100
        self.assertFalse(clear(self.sample(2*NS)['team_search']))

    def test_repeated_map_cannot_count(self):
        self.sample(2*NS)
        self.sample(3*NS,False)
        self.sample(4*NS)
        self.assertIsNone(self.e.obsolete(4*NS,self.states,self.grids,self.pending))

    def test_completed_snapshot_review_before_drain(self):
        for j in (2,3,4):
            row=self.sample(j*NS)
        now=4*NS+100_000_000
        ex=self.e
        ex.traffic=SimpleNamespace(canceling={})
        ex.slot=4*NS
        ex.job=Future()
        self.assertIsNone(ex.obsolete(now,self.states,self.grids,self.pending))
        ex.job.set_result((row,[],{'tb1':object()}))
        self.assertIsNone(ex.obsolete(now,self.states,self.grids,self.pending))
        job=ex.job=Future()
        job.set_result((row,[],{}))
        self.assertIsNone(ex.obsolete(5*NS,self.states,self.grids,self.pending))
        self.grids[2]['stamp']+=1
        self.assertIsNone(ex.obsolete(now,self.states,self.grids,self.pending))
        self.grids[2]['stamp']-=1
        i=ex.obsolete(now,self.states,self.grids,self.pending)
        self.assertIn(i,self.pending)
        self.assertIs(ex.job,job)
        log=[]
        self.assertIsNone(ex.step(now,self.states,self.grids,self.pending,None,log,drain=True))
        self.assertIsNone(ex.job)
        self.assertEqual(log,[[4*NS,0,'decision',row,100_000_000]])

    def test_projection_matches_original_f1(self):
        from tools.exp04.frontiers import detect
        from candidate_clearance import circular_costmap
        raw=np.zeros((48,80),np.int16)
        raw[:,39]=100
        raw[:5]=-1
        raw[25:31,20:22]=-1
        raw[24:27,18]=-1
        raw[8:12,56:65]=-1
        poses={1:(.62,.75),2:(1.25,1.65),3:(3.30,1.35)}
        check=all_frontiers(raw,(0,0),.05,poses)
        reference=circular_costmap(raw,80,48,.05,.25)
        for i,(x,y) in poses.items():
            found=detect(reference,{i:(int(y/.05),int(x/.05))})
            self.assertEqual(check[i],(found.free_visited,sum(len(r.projected)>2 for r in found.regions)))


if __name__=='__main__':
    import sys
    for name in sys.argv[1:]:
        report(name)
