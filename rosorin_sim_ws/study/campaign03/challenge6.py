"""B5 plus an early move-aside request on receipt of a successful retreat."""
import math
import os

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav import campaign, fleet_frontier
from nav.faster_frontier import install, ranked_groups
from nav.traffic import GAP, NS
from study.campaign03 import challenge, challenge2, challenge3
from study.campaign03.challenge4 import LIMIT_M
from study.campaign03.challenge5 import Combined, direct


def clearance(starts,states,grids,i,dest):
    """Screen the straight move-aside corridor before commissioning Nav2.

    The ordinary traffic coordinator subsequently checks actual received plans.
    No vehicle can be assumed to follow the proposed straight segment.
    """
    m=grids[i]
    a,b=starts[i]
    begin=challenge3.position(starts,states,i)
    res=m['res']
    lane=np.linspace(begin,dest,1+math.ceil(math.dist(begin,dest)/(.5*res)))
    cells=np.array(m['cells']).reshape(-1,m['width'])
    r=np.floor((lane[:,1]-b-m['y'])/res).astype(int)
    c=np.floor((lane[:,0]-a-m['x'])/res).astype(int)
    if (r<0).any() or (r>=cells.shape[0]).any() or (c<0).any() or (c>=cells.shape[1]).any():
        return None
    known=distance_transform_edt(np.pad(cells==0,1))[1:-1,1:-1]*res
    free=float(known[r,c].min())
    if free<.30+res:
        return None
    margin=math.inf
    for j,s in states.items():
        if j==i:
            continue
        path=[challenge3.position(starts,states,j)]
        if s['status'] in ('active','pending'):
            if not s['path']:
                return None
            u,v=starts[j]
            path.extend((x+u,y+v) for x,y in s['path'])
        # All points and segments, including sparse parts of received paths.
        margin=min(margin,float(np.linalg.norm(lane-path[0],axis=1).min()))
        for p,q in zip(path,path[1:]):
            d=np.array(q)-p
            if d@d>0:
                f=np.clip(((lane-p)@d)/(d@d),0,1)
                margin=min(margin,float(np.linalg.norm(lane-p-f[:,None]*d,axis=1).min()))
    if margin<GAP+res:
        return None
    return dict(map_clearance_m=free,peer_clearance_m=margin,grid_stamp=m['stamp'])


class Early(challenge.Introduction):
    overlap=None
    interrupted=False

    def on_cancel(self,i,seq,now):
        if self.overlap and not self.exploring:
            self.interrupted=True
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.exploring or drain:
            return super().step(t,states,grids,pending,send,log,drain=drain)
        if self.interrupted:
            return 'overlap_canceled'
        if self.overlap:
            for i,seq,goal in self.overlap:
                s=states[i]
                if s['seq']!=seq or s['status'] in ('pending','active'):
                    return
                if s['status']!='succeeded':
                    return 'overlap_'+s['status']
            for i,seq,goal in self.overlap:
                p=challenge3.position(self.starts,states,i)
                error=math.dist(p,goal)
                log.append([t,i,'position_check',seq,error,LIMIT_M])
                if error>LIMIT_M:
                    return 'unconfirmed_position'
                if i==self.other:
                    a,b=self.starts[self.first]
                    u,v=self.starts[i]
                    if abs((p[0]-a)*(v-b)-(p[1]-b)*(u-a))/math.dist((a,b),(u,v))<1.:
                        return 'not_clear'
                log.append([t,i,'position_confirmed',seq,'make_space' if i==self.other else 'approach',*p])
            pending.clear()
            self.initial.clear()
            self.phase='through'
            self.exploring=True
            log.append([t,0,'intro_end'])
            return Combined.step(self,t,states,grids,pending,send,log)

        if self.initial and len(pending)==1 and set(pending)==set(self.initial):
            first=next(iter(pending))
            if first in (1,3) and states[first]['status']=='active' and states[first]['seq']==pending[first]:
                other=4-first
                retreat=next((e for e in reversed(log) if e[1]==other and e[2]=='retreat_result'),None)
                s=states[other]
                if (retreat and retreat[3]==s['seq'] and s['status']==retreat[4]=='succeeded'
                        and all(0<=t-g['stamp']<2*NS for g in grids.values())):
                    goals={e[3]:e[4:6] for e in log if e[2]=='sent'}
                    p=challenge3.position(self.starts,states,other)
                    error=math.dist(p,goals[s['seq']])
                    if error<=LIMIT_M:
                        choice=direct(self.starts,states,grids[first],first,other,0)
                        side=-choice[1] if choice else 0
                        option=challenge3.choose(self.starts,states,grids[other],other,other,side,True)
                        if option:
                            xy,park_side=option
                            proof=clearance(self.starts,states,grids,other,xy)
                            if proof:
                                self.first,self.other,self.side=first,other,park_side
                                log.append([t,other,'position_check',s['seq'],error,LIMIT_M])
                                log.append([t,0,'priority_observed',first,other])
                                send(other,*xy)
                                self.overlap=[(i,pending[i],goal) for i,goal in (
                                    (first,goals[pending[first]]),(other,xy))]
                                log.append([t,other,'crossing_goal',pending[other],'make_space',*xy])
                                log.append([t,other,'early_clearance',pending[other],proof])
                                return
        return super().step(t,states,grids,pending,send,log)


if __name__=='__main__':
    if os.environ.get('ROSORIN_FLEET_STOP')!='1' or os.environ.get('ROSORIN_SIM_CONTROL')!='fresh':
        raise SystemExit('Require fresh control and the 05 SLAM + deskew bundle')
    install()
    if fleet_frontier.FleetAudit.ranked_groups is not ranked_groups:
        raise RuntimeError('Missing accelerated frontier installer')
    fleet_frontier.Explorer=Combined
    challenge.Introduction=Early
    base_setup=campaign.setup

    def setup(out,args):
        if not args.wmm:
            raise ValueError('Requires --wmm')
        args.passage='observed-overlap-v6'
        args.release_m=LIMIT_M
        args.frontier='stand-off'
        args.accelerated=True
        return base_setup(out,args)

    campaign.setup=setup
    challenge2.main()
