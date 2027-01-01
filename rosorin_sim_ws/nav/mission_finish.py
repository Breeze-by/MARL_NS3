"""Optional mission-level review. Only delivered grids, poses and job status enter here."""
from collections import deque
from math import dist, floor, hypot, sqrt

import numpy as np
from scipy.ndimage import label, binary_dilation, minimum_filter, distance_transform_edt

from nav.seed_recovery import Explorer as SeedExplorer
from nav.finish import fresh, can_turn, rotation_envelope, NS
from nav.traffic import positions
from candidate_clearance import circular_costmap


def all_frontiers(grid,origin,res,poses):
    """F1 before peer route suppression, including busy cars. Never force a seed free.

    Four-connected free components, eight-connected unknown boundaries.
    The first boundary in row-major order claims a shared projected free cell.
    """
    h,w=grid.shape
    cost=circular_costmap(grid,w,h,res,.25)
    components,_=label(cost==0)
    sizes=np.bincount(components.ravel())
    cache={0:(0,0)}
    result={}
    for i,(x,y) in poses.items():
        r,c=floor((y-origin[1])/res),floor((x-origin[0])/res)
        tag=components[r,c] if 0<=r<h and 0<=c<w else 0
        if tag not in cache:
            free=components==tag
            edge=(cost<0)&binary_dilation(free)
            groups,n=label(edge,np.ones((3,3),bool))
            retained=0
            if n:
                groups[groups==0]=n+1
                owners=minimum_filter(groups,footprint=np.array([[0,1,0],[1,0,1],[0,1,0]]),
                                     mode='constant',cval=n+1)
                counts=np.bincount(owners[free],minlength=n+2)
                retained=int(np.count_nonzero(counts[1:n+1]>2))
            cache[tag]=int(sizes[tag]),retained
        result[i]=cache[tag]
    return result


def clear(components):
    return len(components)==3 and all(size>1 and retained==0 for size,retained in components.values())


class Explorer(SeedExplorer):
    """End redundant travel, never certify completion in this early review."""
    shared_clearance=False

    def __init__(self,starts):
        super().__init__(starts)
        self.empty_views=deque(maxlen=3)
        self.requested=None
        self.verify_cancel={}
        self.turn_clearance=rotation_envelope()+self.alloc.navigation_goal_tolerance_m
        self.distances={}

    def valid(self,robot,x,y):
        if not super().valid(robot,x,y):
            return False
        # Reserve the padded turning disk at the goal, including arrival
        # error. Only known occupied cells constrain a new frontier here.
        # Actual in-place scans still require fully known free space.
        i=int(robot[-1])
        m=self.grids[i]
        dx=x-self.starts[i][0]-m['x']
        dy=y-self.starts[i][1]-m['y']
        if not self.turn_space(i,m,dx,dy,m['res']):
            return False
        if not self.shared_clearance:
            return True
        # A parked peer can see the far face of a corner before its owner.
        # Keep the local test above; only add occupied cells of the same
        # delivered F1 snapshot. No edits to the grid or its connectivity.
        common=self.alloc.map
        a,b=common['origin']
        return self.turn_space('team',common,x-a,y-b,common['resolution'])

    def turn_space(self,key,m,dx,dy,res):
        if key not in self.distances:
            cells=np.asarray(m['cells'])
            occupied=(cells.reshape(-1,m['width']) if cells.ndim==1 else cells)==100
            self.distances[key]=distance_transform_edt(~occupied)*res if occupied.any() else None
        field=self.distances[key]
        if field is None:
            return True
        c,r=floor(dx/res),floor(dy/res)
        offset=hypot(dx-(c+.5)*res,dy-(r+.5)*res)
        return field[r,c]>=self.turn_clearance+offset+res/sqrt(2)

    def compute(self,now,states,grids,expected):
        self.distances.clear()
        row,finished,goals=super().compute(now,states,grids,expected)
        # Reuse the actual self-masked grid from this single F1 decision.
        # A positive idle frontier is enough to veto cancellation. Never infer
        # exhaustion from a busy car's empty candidate list.
        if goals or row['frontiers'] or not expected or not fresh(now,states,grids):
            self.empty_views.clear()
            return row,finished,goals
        m=self.alloc.map
        review=all_frontiers(m['cells'],m['origin'],m['resolution'],positions(self.starts,states))
        row['team_search']=review
        stamps=tuple(row['map_stamps'])
        if not clear(review):
            self.empty_views.clear()
        else:
            if self.empty_views and now-self.empty_views[-1][0]>=2*NS:
                self.empty_views.clear()
            if not self.empty_views or all(b>a for a,b in zip(self.empty_views[-1][1],stamps)):
                self.empty_views.append((now,stamps))
        row['empty_reviews']=len(self.empty_views)
        return row,finished,goals

    def obsolete(self,t,states,grids,pending):
        """Return one owner for Dispatch's normal drain + cancellation process."""
        # Dispatch asks for a cancellation immediately before calling step.
        # The original drain still owns the future, logging, deadline and
        # terminal processing. Never wait for or consume an unfinished job.
        if self.job is not None:
            if not self.job.done() or t-self.slot>=NS:
                return None
            _,_,new_goals=self.job.result()
            if new_goals:
                return None
        if (self.scans or self.relocating or self.paused or len(self.empty_views)<3
                or not pending or not fresh(t,states,grids)):
            return None
        t0,_=self.empty_views[0]
        last,stamps=self.empty_views[-1]
        if (last-t0<2*NS or t-last>=NS or tuple(grids[i]['stamp'] for i in sorted(grids))!=stamps
                or not any(a['status']=='succeeded' for a in self.alloc.history)):
            return None
        # Preserve traffic holds and avoid disrupting final orientation checks.
        pos=positions(self.starts,states)
        options=[]
        for i,seq in pending.items():
            s=states[i]
            r=self.alloc.robots[f'tb{i}']
            if (self.issued.get(i)!=seq or s['seq']!=seq or s['status']!='active'
                    or r.state!='active' or not r.uuid or r.uuid!=s['uuid']
                    or s.get('waiting') or s.get('blocked') or r.started>t0/NS
                    or not can_turn(i,states,grids,self.starts)):
                continue
            distance=dist(r.target,pos[i])
            if distance>.40:
                options.append((distance,i,seq))
        if options:
            _,i,seq=max(options)
            self.requested=(i,seq)
            return i

    def on_cancel(self,i,seq,now):
        if not super().on_cancel(i,seq,now):
            return False
        if self.requested==(i,seq):
            self.verify_cancel[i]=seq
            self.requested=None
            self.empty_views.clear()
        return True

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        if (self.verify_cancel and not drain and rotate and self.job is None and
                not self.scans and not self.relocating and fresh(t,states,grids)):
            for i,seq in list(self.verify_cancel.items()):
                s=states[i]
                if s['seq']!=seq or s['status']!='canceled' or i in pending:
                    continue
                del self.verify_cancel[i]
                if can_turn(i,states,grids,self.starts):
                    self.scans[i]=rotate(i)
                    self.scan_start=t
                    self.recent.clear()
                    log.append([t,i,'rescan',self.scans[i]])
                    return
                # If the measured stop cannot turn, retain the base wait,
                # bounded retreat and blocked checks. Never invent a result.
        return super().step(t,states,grids,pending,send,log,drain=drain,
                            rotate=rotate,reposition=reposition)
