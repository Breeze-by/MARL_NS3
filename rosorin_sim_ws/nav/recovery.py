"""Receipt-only traffic coordinator for a dispatcher with one recovery slot.

Use this Traffic in place of nav.traffic.Traffic. All tasks still go through the
existing dispatch, radio, Nav2 and per-car command gates. No map or robot IDs
are built into the choice of priorities or retreat points.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from nav.traffic import Traffic as BaseTraffic, NS, GAP, positions


class Traffic(BaseTraffic):
    def __init__(self,starts):
        super().__init__(starts)
        self.escape=None

    def retreat(self,i,states,grids):
        # Also performs the original freshness, pose, grid and history checks.
        fallback=super().retreat(i,states,grids)
        if fallback is None:
            return None
        m=grids[i]
        res=m['res']
        cells=np.asarray(m['cells']).reshape(-1,m['width'])
        free=distance_transform_edt(np.pad(cells==0,1))*res
        a,b=self.starts[i]
        pos=positions(self.starts,states)
        peers=[p for k,p in pos.items() if k!=i]
        previous=pos[i]
        required=max(GAP,min(math.dist(previous,p) for p in peers)+.25)
        options=[]
        length=0.
        for q in reversed(self.history[i]):
            ds=math.dist(previous,q)
            length+=ds
            if ds>.13 or length>2.0:
                break
            r=math.floor((q[1]-b-m['y'])/res)
            c=math.floor((q[0]-a-m['x'])/res)
            if not (0<=r<cells.shape[0] and 0<=c<cells.shape[1]):
                break
            gap=min(math.dist(q,p) for p in peers)
            clearance=free[r+1,c+1]
            if clearance<.30+res or gap<.70:
                break
            if math.dist(q,pos[i])>=math.dist(fallback,pos[i]) and gap>=required:
                # Prefer an open stop, then a shorter escape once the
                # clearance budget is met. No guessed or unobserved side bay.
                options.append((min(.70,clearance),-length,q))
            previous=q
        if not options:
            return None
        width,_,target=max(options)
        # Preserve the old normal retreat in uniformly constrained areas.
        if width<.50+res and any(q==fallback for _,_,q in options):
            target=fallback
        self.escape=(i,states[i]['seq'])
        return target

    def update(self,now_ns,states):
        out=super().update(now_ns,states)
        if self.escape is None:
            return out
        car,old=self.escape
        s=states.get(car)
        if s is None:
            return out
        if s['seq']!=old and s['status'] not in ('active','pending'):
            self.escape=None
            return out
        # Dispatch drains one recovery at a time. Previously a second cancel
        # could be latched for a waiting peer while Dispatch silently ignored
        # it. Once physically clear it could never receive the required go.
        # Keep it waiting only while the live path conflict still exists.
        for i in list(self.canceling):
            if i!=car:
                self.canceling.pop(i)
                if out.get(i)=='cancel':
                    if states[i].get('waiting'):
                        del out[i]
                    else:
                        out[i]='wait'
        return out
