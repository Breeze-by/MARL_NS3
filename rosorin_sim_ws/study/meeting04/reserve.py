"""B6 with early conflict detection on actual received plans, before a mutual stop."""
import math
import os

import numpy as np

from nav import campaign, fleet_frontier, scenes, traffic
from nav.faster_frontier import install
from nav.recovery import Traffic
from nav.traffic import GAP, NS
from study.campaign03 import challenge, challenge3
from study.campaign03.challenge4 import LIMIT_M
from study.campaign03.challenge5 import Combined
from study.campaign03.challenge6 import Early, clearance


def overlap(starts,states,a,b):
    # A single intersection at a crossing is not an opposing shared route.
    paths=[]
    for i in (a,b):
        points=states[i]['path']
        if len(points)<2:
            return 0.
        p=np.asarray(points)
        now=(states[i]['x'],states[i]['y'])
        nearest=int(np.argmin(((p-now)**2).sum(axis=1)))
        paths.append(p[nearest:]+starts[i])
    p,q=paths
    d=p[-1]-p[0]
    e=q[-1]-q[0]
    if d@e>=-.8*math.hypot(*d)*math.hypot(*e):
        return 0.
    near=np.min(np.sum((p[:,None,:]-q[None,:,:])**2,axis=2),axis=1)<(GAP/2)**2
    if not near.any():
        return 0.
    ids=np.flatnonzero(near)
    # Do not join isolated intersections separated by unrelated stretches.
    runs=np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)
    return max(float(np.ptp(p[run]@d)/math.hypot(*d)) for run in runs)


def parking(starts,states,grids,i,t):
    if any(not 0<=t-g['stamp']<2*NS for g in grids.values()):
        return None
    # Preserve the B6 lateral and occupancy requirements. Prefer the side
    # requiring less rotation to reach from the measured current heading.
    x,y=challenge3.position(starts,states,i)
    options=[]
    for side in (-1,1):
        choice=challenge3.choose(starts,states,grids[i],i,i,side,True)
        if choice:
            xy,_=choice
            proof=clearance(starts,states,grids,i,xy)
            if proof:
                angle=math.atan2(xy[1]-y,xy[0]-x)
                turn=abs(math.remainder(angle-states[i]['yaw'],2*math.pi))
                options.append((turn,side,xy,proof))
    return min(options) if options else None


class Reservation(Traffic):
    request=None
    approved=None

    def retreat(self,i,states,grids):
        if self.request==(i,states[i]['seq']):
            self.request=None
            option=parking(self.starts,states,grids,i,self.now)
            if option:
                _,side,xy,proof=option
                self.approved=(i,side,xy,proof)
                self.escape=(i,states[i]['seq'])
                return xy
        # If the bay changed after cancellation, use ordinary B6 recovery.
        return super().retreat(i,states,grids)


class Approach(Early):
    attempted=False

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if not drain and not self.exploring and self.initial:
            coordinator=self.traffic
            if coordinator.approved:
                other,side,xy,proof=coordinator.approved
                coordinator.approved=None
                first=self.first
                result=next(e for e in reversed(log) if e[1]==other and e[2]=='retreat_result')
                if result[4]!='succeeded':
                    return 'bay_'+result[4]
                goals={e[3]:e[4:6] for e in log if e[2]=='sent'}
                self.side=side
                self.overlap=[(first,pending[first],goals[pending[first]]),(other,result[3],xy)]
                log.append([t,other,'early_clearance',result[3],proof])
            if self.overlap:
                # An independent third task must not be forgotten on handoff.
                for i,seq in pending.items():
                    if i not in (self.first,self.other) and (states[i]['seq']!=seq or
                            states[i]['status'] in ('pending','active')):
                        return
            elif not self.attempted and not coordinator.canceling:
                tasks={e[3]:(e[0],e[4:6]) for e in log if e[2]=='sent'}
                active=[]
                for i,s in states.items():
                    if s['status']!='active' or self.initial.get(i)!=s['seq']:
                        continue
                    sent,xy=tasks[s['seq']]
                    if (not s['path'] or not sent<=s['plan_stamp']<=t
                            or t-s['plan_stamp']>1_500_000_000):
                        return
                    end=np.add(s['path'][-1],self.starts[i])
                    if math.dist(end,xy)>LIMIT_M:
                        return
                    active.append((s['seq'],i))
                active.sort()
                for k,(seq,first) in enumerate(active):
                    for n,other in active[k+1:]:
                        span=overlap(self.starts,states,first,other)
                        if span<GAP:
                            continue
                        option=parking(self.starts,states,grids,other,t)
                        if option:
                            self.attempted=True
                            self.first,self.other=first,other
                            coordinator.request=(other,n)
                            coordinator.canceling[other]=n
                            log.append([t,0,'opposing_plans',first,other,seq,n,span,option[3]])
                            return
        return super().step(t,states,grids,pending,send,log,drain=drain)


def main(crossing,approach=Approach):
    if os.getenv('ROSORIN_FLEET_STOP')!='1' or os.getenv('ROSORIN_SIM_CONTROL')!='fresh':
        raise SystemExit('Requires V4')
    os.environ["ROSORIN_PLAN_TIME"]="1"
    install()
    fleet_frontier.Explorer=crossing
    challenge.Introduction=approach
    traffic.Traffic=Reservation
    original=campaign.setup

    def setup(out,args):
        if not args.wmm:
            raise ValueError('Requires --wmm')
        args.passage="observed-plans"
        args.approach=approach.__name__
        args.crossing=crossing.__name__
        args.release_m=LIMIT_M
        args.frontier='stand-off'
        args.accelerated=True
        args.recovery='observed-retreat-v3'
        campaign.scene=scenes.scene
        return original(out,args)

    campaign.setup=setup
    challenge.main()


if __name__=='__main__':
    main(Combined)
