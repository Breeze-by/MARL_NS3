"""At most one short, observed reposition per car before a final in-place scan."""
import math
import numpy as np
from scipy.spatial import cKDTree
from nav.free_spacing import Explorer as SpacedExplorer
from nav.finish import NS, can_turn, fresh
from nav.traffic import GAP, positions


def short_return(i,starts,states,grid,trail):
    """Select a real reported pose. The local planner and all motion gates remain active."""
    xy=positions(starts,states)
    p=np.array(xy[i])
    peers=np.array([v for k,v in xy.items() if k!=i])
    cells=np.asarray(grid['cells']).reshape(-1,grid['width'])
    res=grid['res']
    origin=np.array(starts[i])+(grid['x'],grid['y'])
    # Include unknown cells and the map border. Query actual metric points
    # instead of rounding to a free grid centre next to a wall.
    occupied=np.argwhere(np.pad(cells,1,constant_values=-1)!=0)[:,::-1]
    obstacles=cKDTree((occupied-.5)*res+origin)
    def safe(a,b):
        # Exact point-to-segment clearance with half the cell diagonal
        # reserved. Include every obstacle that could intersect this tube.
        delta=np.subtract(b,a)
        radius=.21+res/math.sqrt(2)
        def clear(points,limit):
            offsets=points-a
            length_sq=delta@delta
            if length_sq:
                t=np.clip((offsets@delta)/length_sq,0,1)
                offsets-=t[:,None]*delta
            return np.all(np.linalg.norm(offsets,axis=1)>limit)
        nearby=obstacles.query_ball_point(a+.5*delta,radius+.5*np.linalg.norm(delta))
        return clear(obstacles.data[nearby],radius) and clear(peers,GAP)

    last=p
    length=0.
    for point in reversed(trail):
        segment=math.dist(last,point)
        length+=segment
        if segment>.13 or length>.85 or not safe(last,point):
            break
        last=point
        if math.dist(p,point)<.35:
            continue
        # Reserve a free turn position, including a 10 cm arrival allowance.
        if (obstacles.query(point)[0] >= .35+res/math.sqrt(2)
                and min(math.dist(point,q) for q in peers)>=GAP+.10 and safe(p,point)):
            return tuple(map(float,point))


class Explorer(SpacedExplorer):
    def __init__(self,starts):
        super().__init__(starts)
        self.relocating=None
        self.attempted=set()

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        if self.relocating:
            i,seq,target=self.relocating
            if i in pending:
                return
            s=states[i]
            if s['seq']!=seq or s['status']!='succeeded':
                log.append([t,i,'finish_evidence','return_failed',False])
                return 'blocked'
            if self.arrived is None:
                self.arrived=t
            # Recheck actual arrival, not the originally proposed scan point.
            if not fresh(t,states,grids) or grids[i]['stamp']<=self.arrived:
                if t-self.arrived<3*NS:
                    return
                log.append([t,i,'finish_evidence','no_post_return_map',False])
                return 'blocked'
            if (math.dist(positions(self.starts,states)[i],target)>.10 or
                    not can_turn(i,states,grids,self.starts)):
                log.append([t,i,'finish_evidence','unsafe_scan_after_return',False])
                return 'blocked'
            self.relocating=None
            self.scans[i]=rotate(i)
            self.scan_start=t
            log.append([t,i,'rescan',self.scans[i]])
            return

        reason=super().step(t,states,grids,pending,send,log,drain=drain,rotate=rotate)
        if (reason!='blocked' or drain or pending or not reposition or not rotate or
                not fresh(t,states,grids) or log[-1][3]!='unconfirmed_terminal'):
            return reason
        for i,s in states.items():
            if (i in self.attempted or s['status'] not in ('canceled','aborted','rejected')
                    or can_turn(i,states,grids,self.starts)):
                continue
            target=short_return(i,self.starts,states,grids[i],self.traffic.history[i])
            if target is None:
                continue
            self.attempted.add(i)
            self.recent.clear()
            log[-1][2]='return_evidence'
            seq=reposition(i,*target)
            self.relocating=(i,seq,target)
            self.arrived=None
            log.append([t,i,'reobserve_return',seq,*target])
            return
        return reason
