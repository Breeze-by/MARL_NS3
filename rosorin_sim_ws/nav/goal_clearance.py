"""Re-evaluate an active goal using only the car's latest delivered SLAM grid."""
import json
import math

from nav.configure import FLEET_PADDING, FOOTPRINT

X,Y=zip(*json.loads(FOOTPRINT))


def occupied(m,xy):
    # Final goals face map +X. Check intersection with occupied cell boxes
    # using the same padded rectangle as Nav2. A circular proxy cancels
    # feasible goals beside a wall. Unknown cells provide no evidence.
    res=m['res']
    x=xy[0]-m['x']
    y=xy[1]-m['y']
    w=m['width']
    h=len(m['cells'])//w
    left=max(0,math.floor((x+min(X)-FLEET_PADDING)/res))
    right=min(w,math.ceil((x+max(X)+FLEET_PADDING)/res))
    bottom=max(0,math.floor((y+min(Y)-FLEET_PADDING)/res))
    top=min(h,math.ceil((y+max(Y)+FLEET_PADDING)/res))
    # Nav2 may still rotate into place near a padded corner. Require an
    # occupied center inside the front overhang plus half a map cell too.
    limit=max(X)+FLEET_PADDING+.5*res
    return any(m['cells'][r*w+c]==100 and
               math.hypot((c+.5)*res-x,(r+.5)*res-y)<=limit
               for r in range(bottom,top) for c in range(left,right))


class GoalClearance:
    def __init__(self):
        self.targets={}
        self.suspect={}

    def sent(self,i,seq,xy):
        self.targets[i]=(seq,xy)
        self.suspect.pop(i,None)

    def invalid(self,t,states,grids):
        for i,(seq,xy) in self.targets.items():
            s,m=states[i],grids[i]
            stamp=m['stamp']
            if (s['seq']!=seq or s['status']!='active' or not 0<=t-stamp<2_000_000_000
                    or not occupied(m,xy)):
                self.suspect.pop(i,None)
                continue
            first=self.suspect.setdefault(i,stamp)
            if stamp-first>=500_000_000:
                return i
