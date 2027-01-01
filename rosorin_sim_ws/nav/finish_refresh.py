"""Opt-in async review of a newer delivered snapshot. No extra worker or ROS inputs."""
from copy import copy
from time import perf_counter_ns

import numpy as np

from nav.fleet_frontier import merge
from nav.mission_finish import Explorer as Mission, all_frontiers, clear
from nav.finish import fresh, NS
from nav.traffic import GAP, positions


def review(grids,starts,poses):
    """No allocator access. Apply only the original self-footprint observation rule."""
    began=perf_counter_ns()
    grid,local,origin,res=merge(grids,starts)
    r,c=np.ogrid[:grid.shape[0],:grid.shape[1]]
    for i,(x,y) in poses.items():
        d2=((c+.5)*res+origin[0]-x)**2+((r+.5)*res+origin[1]-y)**2
        grid[(d2<.18**2)&(local[f'tb{i}']==0)]=0
    result=all_frontiers(grid,origin,res,poses)
    return result,perf_counter_ns()-began


class Explorer(Mission):
    def __init__(self,starts):
        super().__init__(starts)
        # A new goal must allow the full arrival disk alongside a parked
        # peer. Do not inflate the start cell or change route connectivity.
        self.alloc.idle_body_goal_clearance_m=GAP+self.alloc.navigation_goal_tolerance_m
        self.refresh=None
        self.checked=None

    def log_review(self,t,status,entry,**evidence):
        self.traffic.log.append([t,0,'frontier_refresh',dict(
            status=status,slot_ns=entry['slot'],request_ns=entry['start'],
            elapsed_ns=t-entry['start'],map_stamps=entry['stamps'],**evidence)])

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        # Never enqueue another review ahead of a regular decision. A running
        # snapshot owns only its private inputs, and its expired result is lost.
        if self.refresh and (t>=self.next or drain):
            entry=self.refresh
            self.refresh=None
            entry['job'].cancel()
            self.log_review(t,'drain' if drain else 'expired',entry)
        return super().step(t,states,grids,pending,send,log,drain=drain,
                            rotate=rotate,reposition=reposition)

    def obsolete(self,t,states,grids,pending):
        if self.job is not None:
            if not self.job.done() or t-self.slot>=NS:
                return None
            if self.job.result()[2]:
                return None
        if (self.scans or self.relocating or self.paused or not pending
                or not fresh(t,states,grids) or len(self.empty_views)<3):
            return None
        last,prior=self.empty_views[-1]
        if (last-self.empty_views[0][0]<2*NS or t-last>=NS or t>=self.next or
                not any(a['status']=='succeeded' for a in self.alloc.history)):
            return None
        stamps=tuple(grids[i]['stamp'] for i in sorted(grids))
        if stamps==prior:
            return super().obsolete(t,states,grids,pending)

        if self.refresh:
            entry=self.refresh
            if not entry['job'].done():
                return None
            self.refresh=None
            result,work=entry['job'].result()
            detail=dict(team_search=result,work_ns=work)
            if entry['slot']!=last or t-entry['start']>=NS:
                self.log_review(t,'expired',entry,**detail)
                return None
            if not clear(result):
                self.empty_views.clear()
                self.log_review(t,'not_empty_or_disconnected',entry,**detail)
                return None
            if entry['stamps']==stamps and entry['pending']==pending:
                # Add a genuine fourth observation without disturbing the
                # three normal decisions or extending the original deadline.
                # Reuse the frozen live checks for identity, safe turn, goal
                # age, distance, authorization and map equality verbatim.
                view=copy(self)
                view.empty_views=(*self.empty_views,(entry['start'],entry['stamps']))
                i=Mission.obsolete(view,t,states,grids,pending)
                if i is not None:
                    self.requested=view.requested
                self.log_review(t,'request_cancel' if i else 'live_veto',entry,owner=i,**detail)
                return i
            self.log_review(t,'superseded',entry,**detail)

        if (self.checked==(last,stamps) or self.next-t<200_000_000
                or any(new<old for new,old in zip(stamps,prior))):
            return None
        # Copy the delivered cells once into immutable tuples. Incoming
        # callbacks may subsequently replace any of the three latest grids.
        private={i:dict(m,cells=tuple(m['cells'])) for i,m in grids.items()}
        self.checked=last,stamps
        job=self.worker.submit(review,private,self.starts.copy(),positions(self.starts,states))
        self.refresh=dict(job=job,slot=last,start=t,stamps=stamps,pending=pending.copy())
        return None
