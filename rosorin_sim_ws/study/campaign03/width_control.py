"""Wide-room F1 control. Use --replay for strictly offline paired decisions."""
import csv
import json
from pathlib import Path
import runpy
import sys
from unittest.mock import patch

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav import fleet_frontier as f1

HERE = Path(__file__).resolve().parent


class Radial(f1.Explorer):
    """Restore only the radial goal veto and the original F1 point sampler."""
    def compute(self, now, states, grids, expected):
        def radial(occupied, **kwargs):
            return distance_transform_edt(~occupied)*grids[1]['res'] < .60

        # The fleet process runs one Explorer with one decision worker.
        with patch.object(f1,'maximum_filter',radial), patch.object(
                f1.FleetAudit,'points',f1.adapter.CandidateAudit.points):
            return super().compute(now,states,grids,expected)


def observations(task):
    root=Path('/mnt/local-runs')/task
    slot,=json.loads((root/'plan.json').read_text())['slots']
    case=slot['identity']
    robots=json.loads((root/'prepared'/f'{case}.business.json').read_text())['robots']
    starts={i:(r['x'],r['y']) for i,r in enumerate(robots,1)}
    directory=root/case/'controller'
    with (directory/'allocation-events.jsonl').open() as events:
        for line in events:
            if not line.startswith('{"kind": "traditional_real_decision"'):
                continue
            entry=json.loads(line)
            obs=entry['observed_state_and_candidates']
            grids={}
            with np.load(directory/'policy-trace'/Path(entry['input_npz']).name) as snap:
                for i in starts:
                    k=f'tb{i}_local_'
                    x,y=snap[k+'origin']
                    grid=snap[k+'cells']
                    sec,ns=snap[k+'header_stamp']
                    grids[i]=dict(x=x,y=y,res=float(snap[k+'resolution']),width=grid.shape[1],
                                  cells=grid.flatten(),stamp=int(sec)*10**9+int(ns))
            yield case,starts,obs,grids


def decide(arm,starts,obs,grids):
    ex=arm(starts)
    a=ex.alloc
    # Reconstruct the original observations each time. Neither arm can change
    # a later input, mission history, accepted goal, pose or navigation result.
    a.history=list(obs['history'])
    for h in a.history:
        if h['status']=='succeeded':
            a.visited.append(h['target'])
        if h['status'] in ('aborted','rejected','invalid_local_goal'):
            a.failed[h['robot']].append(h['target'])
    states={}
    for row in obs['robots']:
        name=row['id']
        r=a.robots[name]
        i=int(name[-1])
        x,y,yaw=row['pose']
        states[i]=dict(x=x-starts[i][0],y=y-starts[i][1],yaw=yaw,stamp=round(row['pose_stamp']*1e9))
        r.state,r.token,r.target,r.uuid=row['state'],row['task_token'],row['target'],row['action_uuid']
        r.last_success,r.last_status=row['last_success'],row['last_status']
        r.condition,r.cancel_requested=row['condition'],row['cancel_requested']
        if row['goal_duration_s'] is not None:
            r.started=obs['sim_stamp']-row['goal_duration_s']
    # No new lifecycle event: every action transition has already been applied.
    data,_,goals=ex.compute(round(obs['sim_stamp']*1e9),states,grids,{})
    assert all(ex.valid(k,*p) for k,(p,_) in goals.items())
    return [dict(valid=data['candidates'][i],choice=data['choices'][i],
                 goal=goals.get(r['id'],(None,None))[0],
                 retained=data['stages'][r['id']]['retained'],
                 before_cap=data['stages'][r['id']]['before_cap'])
            for i,r in enumerate(obs['robots'])]


def compare():
    rows=[]
    with (HERE.parents[0]/'radio30-fixed/results.csv').open() as stream:
        cohort=[r for r in csv.DictReader(stream) if r['qualified']=='True' and r['case'].startswith('w')]
    for task in cohort:
        for case,starts,obs,grids in observations(task['task']):
            original=decide(Radial,starts,obs,grids)
            current=decide(f1.Explorer,starts,obs,grids)
            for robot,old,new in zip(obs['robots'],original,current,strict=True):
                if old['retained']!=new['retained']:
                    raise ValueError('Different underlying frontier observations')
                rows.append(dict(task=task['task'],arm=task['arm'],case=case,g=obs['sim_stamp'],
                                 robot=robot['id'],state=robot['state'],retained=old['retained'],
                                 before_radial=old['before_cap'],before_strip=new['before_cap'],
                                 radial=old['valid'],strip=new['valid'],goal_radial=old['goal'],
                                 goal_strip=new['goal'],changed=old['goal']!=new['goal']))
    with (HERE/'width-decisions.csv').open('w') as f:
        writer=csv.DictWriter(f,list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    idle=[r for r in rows if r['state']=='idle']
    for arm in ('radial','strip'):
        print(arm,'slots',len(rows),'idle',len(idle),'candidates_before',sum(r['before_'+arm] for r in idle),
              'valid',sum(r[arm] for r in idle),'nonempty',sum(r[arm]>0 for r in idle),
              'dispatches',sum(r['goal_'+arm] is not None for r in idle),'changed',sum(r['changed'] for r in idle))


if __name__=='__main__':
    if sys.argv[1:]==['--replay']:
        compare()
    elif sys.argv[1:2]==['explore'] and '--map' in sys.argv and sys.argv[sys.argv.index('--map')+1]=='w':
        print('F1 control: 0.60 m radial target veto, no extra stand-off views',flush=True)
        with patch.object(f1,'Explorer',Radial):
            runpy.run_module('nav.fleet',run_name='__main__')
    else:
        raise SystemExit('Use --replay or the integrated nav.fleet explore arguments with --map w')
