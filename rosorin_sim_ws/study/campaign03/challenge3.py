"""Same observed encounter as B2; extend it to bidirectional passage before F1+A2."""
import math
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, label

from study.campaign03 import challenge2
from nav import campaign, fleet_frontier

NS=10**9


def position(starts,s,i):
    a,b=starts[i]
    return a+s[i]['x'],b+s[i]['y']


def choose(starts,s,m,i,destination,side,parking):
    """Pick free connected SLAM cells near the opposite launch mark or off its approach."""
    a,b=starts[i]
    u,v=starts[destination]
    k=3 if destination==1 else 1
    dx,dy=u-starts[k][0],v-starts[k][1]
    length=math.hypot(dx,dy)
    dx,dy=dx/length,dy/length
    res=m['res']
    cells=np.asarray(m['cells']).reshape(-1,m['width'])
    r=math.floor((s[i]['y']-m['y'])/res)
    c=math.floor((s[i]['x']-m['x'])/res)
    if not (0<=r<cells.shape[0] and 0<=c<cells.shape[1]):
        return None
    dist=distance_transform_edt(np.pad(cells<=0,1))[1:-1,1:-1]*res
    free,unused=label((cells==0)&(dist>=.28))
    if not free[r,c]:
        return None
    rows,cols=np.nonzero(free==free[r,c])
    x=a+m['x']+(cols+.5)*res
    y=b+m['y']+(rows+.5)*res
    along=(x-u)*dx+(y-v)*dy
    across=(y-v)*dx-(x-u)*dy
    eligible=(along>=-.25)&(along<1.25)&(dist[rows,cols]>=.55)
    if parking:
        eligible &= (abs(across)>=1.15)&(abs(across)<=2.)
        if side:
            eligible &= side*across>0
        score=(along-.2)**2+(abs(across)-1.30)**2-.15*np.minimum(dist[rows,cols],1.)
    else:
        eligible &= abs(across)<.35
        score=along**2+across**2
    for j in starts:
        if j!=i:
            X,Y=position(starts,s,j)
            eligible &= (x-X)**2+(y-Y)**2>1.
    if eligible.any():
        q=np.argmin(np.where(eligible,score,np.inf))
        return (float(x[q]),float(y[q])),(1 if across[q]>0 else -1)


class Crossing(fleet_frontier.Explorer):
    """Called by B2 only after its initial challenges and recovery terminal receipts."""
    phase='resolve'
    issued_crossing=None
    since=None
    failed=False

    def on_cancel(self,i,seq,now):
        if self.issued_crossing and self.issued_crossing[:2]==(i,seq):
            self.failed=True
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.phase=='done':
            return super().step(t,states,grids,pending,send,log,drain=drain)
        if drain:
            return
        if self.phase=='resolve':
            log[-1][2]='intro_end'
            initial={e[3]:e[1] for e in log if e[2]=='sent' and e[1] in (1,3) and
                     not any(x[2]=='retreat' and x[3]==e[3] for x in log)}
            leaders=[e[1] for e in log if e[2]=='succeeded' and e[3] in initial]
            if len(leaders)!=1:
                return 'no_single_priority_from_encounter'
            self.first=leaders[0]
            self.other=4-self.first
            self.phase='make_space'
            self.side=0
            log.append([t,0,'priority_observed',self.first,self.other])
        if self.failed:
            return 'crossing_canceled'
        if self.issued_crossing:
            i,seq,xy=self.issued_crossing
            s=states[i]
            if s['seq']!=seq or s['status'] in ('pending','active'):
                return
            if s['status']!='succeeded':
                return 'crossing_'+s['status']
            p=position(self.starts,states,i)
            if math.dist(p,xy)>.16:
                return 'unconfirmed_position'
            if self.phase in ('make_space','park'):
                a,b=self.starts[self.first]
                u,v=self.starts[self.other]
                lateral=abs((p[0]-a)*(v-b)-(p[1]-b)*(u-a))/math.dist((a,b),(u,v))
                if lateral<1.0:
                    return 'not_clear'
            log.append([t,i,'position_confirmed',seq,self.phase,*p])
            del pending[i]
            self.issued_crossing=None
            self.phase={'make_space':'through','through':'park','park':'return','return':'done'}[self.phase]
            self.since=None
            if self.phase=='done':
                log.append([t,0,'challenge_end'])
                return super().step(t,states,grids,pending,send,log)
        if self.since is None:
            self.since=t
        if t-self.since>4*NS:
            return 'no_observed_'+self.phase
        if any(not 0<=t-g['stamp']<2*NS for g in grids.values()):
            return
        i=self.other if self.phase in ('make_space','return') else self.first
        destination=self.first if self.phase=='return' else self.other
        parking=self.phase in ('make_space','park')
        result=choose(self.starts,states,grids[i],i,destination,-self.side,parking)
        if result is None:
            return
        xy,side=result
        if self.phase=='make_space':
            self.side=side
        send(i,*xy)
        self.issued_crossing=(i,pending[i],xy)
        log.append([t,i,'crossing_goal',pending[i],self.phase,*xy])


if __name__=='__main__':
    fleet_frontier.Explorer=Crossing
    original=campaign.setup
    def setup(out,args):
        args.passage='observed-bidirectional-v3'
        return original(out,args)
    campaign.setup=setup
    challenge2.main()
