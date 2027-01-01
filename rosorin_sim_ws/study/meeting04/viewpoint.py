"""One intermediate observation for a return goal occluded from the bay."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, label

from study.campaign03.challenge3 import position, NS
from study.campaign03.challenge4 import LIMIT_M
from study.campaign03.challenge5 import Combined


def viewpoint(starts,states,grid,i,destination):
    a,b=starts[i]
    x,y=starts[destination]
    yaw=math.atan2(y-b,x-a)
    dx,dy=math.cos(yaw),math.sin(yaw)
    res=grid['res']
    c=np.asarray(grid['cells']).reshape(-1,grid['width'])
    free=distance_transform_edt(np.pad(c==0,1))[1:-1,1:-1]*res
    connected,_=label(free>=.30)
    r=math.floor((states[i]['y']-grid['y'])/res)
    k=math.floor((states[i]['x']-grid['x'])/res)
    if not (0<=r<c.shape[0] and 0<=k<c.shape[1]) or not connected[r,k]:
        return None
    rows,cols=np.nonzero((connected==connected[r,k])&(free>=.30+res))
    u=grid['x']+(cols+.5)*res
    v=grid['y']+(rows+.5)*res
    across=v*dx-u*dy
    progress=u*dx+v*dy
    valid=(abs(across)<.12)&(progress>.8)&(progress<math.hypot(x-a,y-b)-.8)
    for j in starts:
        if j!=i:
            px,py=position(starts,states,j)
            valid &= (u+a-px)**2+(v+b-py)**2>1.
    # Confirm known space along the approach and departure heading as well.
    for j in np.argsort(-progress+2*abs(across)):
        if not valid[j]:
            continue
        s=np.linspace(-.5,.5,1+math.ceil(2./res))
        rr=np.rint(rows[j]+dy*s/res).astype(int)
        cc=np.rint(cols[j]+dx*s/res).astype(int)
        if (min(rr)>=0 and max(rr)<c.shape[0] and min(cc)>=0 and max(cc)<c.shape[1]
                and (free[rr,cc]>=.18+res).all()):
            return (float(a+u[j]),float(b+v[j])),yaw


class Observing(Combined):
    waypoint=None
    observed=False

    def on_cancel(self,i,seq,now):
        if self.waypoint and self.waypoint[:2]==(i,seq):
            self.failed=True
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.waypoint and not drain:
            if self.failed:
                return 'viewpoint_canceled'
            i,seq,xy=self.waypoint
            s=states[i]
            if s['seq']!=seq or s['status'] in ('pending','active'):
                return
            if s['status']!='succeeded' or math.dist(position(self.starts,states,i),xy)>LIMIT_M:
                return 'viewpoint_unconfirmed'
            del pending[i]
            self.waypoint=None
            self.since=t
            log.append([t,i,'viewpoint_confirmed',seq])
        reason=super().step(t,states,grids,pending,send,log,drain=drain)
        if (reason or drain or self.phase!='return' or self.issued_crossing or self.observed
                or self.since is None or t-self.since<NS//2):
            return reason
        i=self.other
        if any(not 0<=t-g['stamp']<2*NS for g in grids.values()):
            return
        choice=viewpoint(self.starts,states,grids[i],i,self.first)
        if choice:
            xy,yaw=choice
            self.observed=True
            send(i,*xy,yaw=yaw)
            self.waypoint=(i,pending[i],xy)
            log.append([t,i,'viewpoint',pending[i],*xy,yaw,grids[i]['stamp']])
