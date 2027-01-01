"""B4 with one observed, off-axis destination replacing two stops where possible."""
import math
import os
from unittest.mock import patch

import numpy as np
from scipy.ndimage import distance_transform_edt, label

from nav import campaign, fleet_frontier
from nav.faster_frontier import install, ranked_groups
from study.campaign03 import challenge2, challenge3
from study.campaign03.challenge4 import StrictCrossing, LIMIT_M


def direct(starts,states,grid,i,destination,side=0):
    """Search deeper in the first vehicle's known component; never infer a side bay."""
    a,b=starts[i]
    u,v=starts[destination]
    length=math.dist((u,v),(a,b))
    dx,dy=(u-a)/length,(v-b)/length
    s=states[i]
    res=grid['res']
    cells=np.asarray(grid['cells']).reshape(-1,grid['width'])
    r=math.floor((s['y']-grid['y'])/res)
    c=math.floor((s['x']-grid['x'])/res)
    clearance=distance_transform_edt(np.pad(cells<=0,1))[1:-1,1:-1]*res
    component,_=label((cells==0)&(clearance>=.28))
    if not (0<=r<cells.shape[0] and 0<=c<cells.shape[1]) or not component[r,c]:
        return None
    rows,cols=np.nonzero((component==component[r,c])&(clearance>=.55))
    x=a+grid['x']+(cols+.5)*res
    y=b+grid['y']+(rows+.5)*res
    along=(x-u)*dx+(y-v)*dy
    across=(y-v)*dx-(x-u)*dy
    valid=(along>=-.25)&(along<3.)&(abs(across)>=1.15)&(abs(across)<=2.)
    if side:
        valid &= side*across>0
    for j in starts:
        if j!=i:
            X,Y=challenge3.position(starts,states,j)
            valid &= (x-X)**2+(y-Y)**2>1.
    if not valid.any():
        return None
    score=(x-a-s['x'])**2+(y-b-s['y'])**2
    k=np.argmin(np.where(valid,score,np.inf))
    return (float(x[k]),float(y[k])),(1 if across[k]>0 else -1)


class Combined(StrictCrossing):
    def step(self,t,states,grids,pending,send,log,*,drain=False):
        original=challenge3.choose

        def choose(starts,observed,m,i,destination,side,parking):
            if self.phase=='make_space':
                # Preserve an observed parking side for the through car. The
                # yielding car must still find and confirm its own clear spot.
                option=direct(starts,observed,grids[self.first],self.first,self.other)
                if option:
                    result=original(starts,observed,m,i,destination,-option[1],True)
                    if result:
                        return result
            if self.phase=='through':
                option=direct(starts,observed,m,i,destination,side)
                if option:
                    # B4's park phase still requires terminal success,
                    # <=0.10 m received pose error and >=1 m lateral offset.
                    self.phase='park'
                    log.append([t,i,'combined_destination',m['stamp'],*option[0]])
                    return option
                log.append([t,i,'no_observed_direct_stop',m['stamp']])
            return original(starts,observed,m,i,destination,side,parking)

        with patch.object(challenge3,'choose',choose):
            return super().step(t,states,grids,pending,send,log,drain=drain)


if __name__=='__main__':
    if os.environ.get('ROSORIN_FLEET_STOP')!='1' or os.environ.get('ROSORIN_SIM_CONTROL')!='fresh':
        raise SystemExit('Require fresh control and the 05 SLAM + deskew bundle')
    install()
    if fleet_frontier.FleetAudit.ranked_groups is not ranked_groups:
        raise RuntimeError('Missing accelerated frontier installer')
    fleet_frontier.Explorer=Combined
    base_setup=campaign.setup

    def setup(out,args):
        if not args.wmm:
            raise ValueError('Requires --wmm')
        args.passage='observed-direct-parking-v5'
        args.release_m=LIMIT_M
        args.frontier='stand-off'
        args.accelerated=True
        return base_setup(out,args)

    campaign.setup=setup
    challenge2.main()
