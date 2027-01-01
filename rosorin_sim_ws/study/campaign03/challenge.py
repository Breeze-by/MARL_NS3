"""One isolated encounter challenge in the existing B world, then normal exploration.

Run in ros.sh as study.campaign03.challenge. Use --check for a dry setup only.
No right-of-way, bottleneck layout, passage region or waypoint route is supplied.
"""
import argparse
import json
import math
import os
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, label

NS = 10**9
CASE = 'b1f1a2'
# Known parking marks only; Gazebo yaw and map registration are both zero.
MARKS = {1:(-2.45,0.), 2:(-3.375,-2.575), 3:(3.75,0.)}


def target(i,starts,states,grid):
    """Pick only a reachable, observed cell in this robot's delivered map."""
    a,b=starts[i]
    s=states[i]
    res=grid['res']
    cells=np.asarray(grid['cells']).reshape(-1,grid['width'])
    r=math.floor((s['y']-grid['y'])/res)
    c=math.floor((s['x']-grid['x'])/res)
    if not (0<=r<cells.shape[0] and 0<=c<cells.shape[1]):
        return None
    # Separate free-centre connectivity from obstacle clearance. Never clear
    # unknown cells to create a route or a goal.
    clearance=distance_transform_edt(np.pad(cells<=0,1))*res
    components,_=label((cells==0)&(clearance[1:-1,1:-1]>=.30))
    if not components[r,c]:
        return None
    ry,cx=np.nonzero(components==components[r,c])
    x=a+grid['x']+(cx+.5)*res
    y=b+grid['y']+(ry+.5)*res
    if i in (1,3):
        u,v=starts[4-i]
        length=math.hypot(u-a,v-b)
        dx,dy=(u-a)/length,(v-b)/length
        along=(x-a)*dx+(y-b)*dy
        side=(x-a)*dy-(y-b)*dx
        valid=(along>=.56*length)&(along<=.75*length)&(abs(side)<=.12)
        score=(along-.65*length)**2+side**2
    else:
        # Third car probes outward on its own observed side.
        dx=a-(starts[1][0]+starts[3][0])/2
        dy=b-(starts[1][1]+starts[3][1])/2
        score=(x-a-dx/math.hypot(dx,dy))**2+(y-b-dy/math.hypot(dx,dy))**2
        valid=score<=.30**2
    for j,(u,v) in starts.items():
        if j!=i:
            valid &= (x-u-states[j]['x'])**2+(y-v-states[j]['y'])**2 >= .80**2
    if not valid.any():
        return None
    k=np.argmin(np.where(valid,score,np.inf))
    return float(x[k]),float(y[k])


class Introduction:
    """Supply only first goals. Existing Dispatch handles all network and motion logic."""
    def __init__(self,starts):
        super().__init__(starts)
        self.begin=None
        self.initial=None
        self.exploring=False

    def on_cancel(self,i,seq,now):
        if not self.exploring and self.initial.get(i)==seq:
            # This task was not issued by the frontier allocator. Dispatch will
            # remove its pending sequence and may request a history-based retreat.
            del self.initial[i]
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if not self.exploring:
            if drain:
                return
            if self.initial is None:
                if self.begin is None:
                    self.begin=t
                if t-self.begin>=5*NS:
                    return 'challenge_no_observed_targets'
                if any(not 0<=t-m['stamp']<2*NS for m in grids.values()):
                    return
                planned={i:target(i,self.starts,states,grids[i]) for i in self.starts}
                if planned[1] is None or planned[3] is None:
                    return
                self.initial={}
                log.append([t,0,'challenge_begin',planned])
                for i,xy in planned.items():
                    if xy is not None:
                        send(i,*xy)
                        self.initial[i]=pending[i]
                return
            for i,seq in list(self.initial.items()):
                s=states[i]
                if s['seq']==seq and s['status'] not in ('pending','active'):
                    log.append([t,i,'challenge_terminal',seq,s['status']])
                    del self.initial[i]
                    del pending[i]
            if self.initial or pending:
                return
            self.exploring=True
            log.append([t,0,'challenge_end'])
        return super().step(t,states,grids,pending,send,log,drain=drain)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out')
    parser.add_argument('--seed',type=int,default=2026124102)
    parser.add_argument('--wifi-seed',type=int,default=41001)
    parser.add_argument('--budget',type=int,default=120)
    parser.add_argument('--wmm',action='store_true')
    parser.add_argument('--check',action='store_true')
    parser.add_argument('--score',action='store_true')
    args=parser.parse_args()
    from nav import scenes
    # Extend only this invocation. The original map files stay read-only.
    scenes.CASES=(*scenes.CASES,CASE)
    original=scenes.scene

    def scene(case):
        cfg=original(case)
        cfg['robots']=[dict(r,x=x,y=y,yaw=0.) for r,(x,y) in zip(cfg['robots'],MARKS.values())]
        return cfg

    scenes.scene=scene
    if args.score:
        from nav.campaign_score import score
        from nav.campaign_traffic import measure
        summary=score(args.out)
        print(json.dumps({'traffic':measure(args.out),'T95_s':summary['T95_s'],'T98_s':summary['T98_s']}))
        return
    from nav import fleet, fleet_frontier

    class Challenge(Introduction, fleet_frontier.Explorer):
        pass

    fleet_frontier.Explorer=Challenge
    if args.check:
        cfg=scene(CASE)
        assert Path(cfg['world_path']).is_file()
        states={i:dict(x=0.,y=0.) for i in MARKS}
        grid=dict(res=.05,width=200,cells=[0]*40000,x=-5.,y=-5.)
        xy={i:target(i,MARKS,states,grid) for i in MARKS}
        assert xy[1][0]>xy[3][0]
        grid['cells']=[-1]*40000
        assert target(1,MARKS,states,grid) is None
        print('Dry setup only',cfg['world_path'],MARKS,xy)
        return
    if os.getenv('ROSORIN_SIM_CONTROL')!='fresh' or not args.out:
        parser.error('Requires ROSORIN_SIM_CONTROL=fresh and a new --out directory')
    args.mode,args.map,args.rate,args.solver='explore','b',1.,'sor0.9'
    args.challenge='simultaneous-observed-intro-v1'
    fleet.launch(args)


if __name__=='__main__':
    main()
