"""Compare independent decisions on saved, centrally received ROSORIN grids.
./ros.sh python3 -B -m nav.fleet_frontier_test
"""
import json
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav.fleet_frontier import Explorer,FleetAudit,adapter


def inputs(task):
    parent=Path('/mnt/local-runs')/task
    case=json.loads((parent/'plan.json').read_text())['slots'][0]['identity']
    agents=json.loads((parent/'prepared'/(case+'.business.json')).read_text())['robots']
    starts={i:(a['x'],a['y']) for i,a in enumerate(agents,1)}
    root=parent/case/'controller'
    data=[json.loads(line) for line in (root/'allocation-events.jsonl').open()
          if line.startswith('{"kind": "traditional_real_decision"')]
    for record in (data[0],data[len(data)//2],data[-1]):
        obs=record['observed_state_and_candidates']
        now=round(obs['sim_stamp']*1e9)
        states={}
        for i,a in enumerate(obs['robots'],1):
            x,y,yaw=a['pose']
            states[i]=dict(x=x-starts[i][0],y=y-starts[i][1],yaw=yaw,seq=0,status='idle',
                           stamp=round(a['pose_stamp']*1e9))
        grids={}
        with np.load(root/'policy-trace'/Path(record['input_npz']).name) as m:
            for i in starts:
                key=f'tb{i}_local_'
                x,y=m[key+'origin']
                sec,ns=m[key+'header_stamp']
                grid=m[key+'cells']
                grids[i]=dict(x=x,y=y,res=float(m[key+'resolution']),stamp=int(sec)*10**9+int(ns),
                              width=grid.shape[1],cells=grid.flatten().tolist())
        yield case,now,starts,states,grids


def compare():
    # Isolate only the two target-generation changes. Both arms use identical
    # accelerated F1, same robot poses and all idle so no historical goals leak.
    for task in ('tbrx3101','tbrx3104','tbrx3105'):
        for case,t,starts,states,grids in inputs(task):
            def radial(occupied,**kwargs):
                return distance_transform_edt(~occupied)*grids[1]['res']<.60
            with patch('nav.fleet_frontier.maximum_filter',radial), patch.object(
                    FleetAudit,'points',adapter.CandidateAudit.points):
                before,_,original=Explorer(starts).compute(t,states,grids,{})
            ex=Explorer(starts)
            begin=perf_counter()
            row,_,goals=ex.compute(t,states,grids,{})
            elapsed=perf_counter()-begin
            print(case,t/1e9,len(original),len(goals),sum(before['candidates']),sum(row['candidates']),
                  round(elapsed,3),row['frontiers'],flush=True)
            assert all(ex.valid(k,*point) for k,(point,_) in goals.items())


def cancellation():
    _,t,starts,states,grids=next(inputs('tbrx3105'))
    e=Explorer(starts)
    pending={}
    def send(i,x,y):
        pending[i]=10+i
    e.step(t,states,grids,pending,send,[])
    e.job.result()
    e.step(t+500_000_000,states,grids,pending,send,[],drain=True)
    assert e.job is None and len(pending)==3
    for i in pending:
        states[i].update(status='active',seq=pending[i],uuid=str(i))
    row,_,goals=e.compute(t+1_000_000_000,states,grids,pending)
    assert not goals and not row['idle'] and row['choices']==[-1,-1,-1]
    target=e.alloc.robots['tb1'].target
    assert e.on_cancel(1,pending.pop(1),t+1_500_000_000)
    _,_,goals=e.compute(t+2_000_000_000,states,grids,pending)
    assert target in e.taboo['tb1'] and not e.valid('tb1',*target)
    assert all(ex=='tb1' and e.valid(ex,*pos) for ex,(pos,_) in goals.items())


if __name__=='__main__':
    print('scene G goals_radial goals_strip candidates_radial candidates_strip host_s frontier_count')
    compare()
    cancellation()
