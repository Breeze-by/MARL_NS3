"""Optional deployment-only acceleration. Call install() before constructing Explorer."""
from time import perf_counter
from unittest.mock import patch
import math

import numpy as np
from scipy.ndimage import label

from nav import fleet_frontier as fleet


def ranked_groups(self,groups,r,column,candidates):
    # F1 emits at most one point per group. Its pre-dedup score uses only
    # group size and centroid. Visit in exact stable high-score-first order.
    ranked=[]
    for gid,cells in groups:
        center=fleet.adapter.frontier.calculate_centroid([p[0] for p in cells],[p[1] for p in cells])
        dist=math.sqrt((r-center[0])**2+(column-center[1])**2)
        ranked.append((len(cells)/(dist+1e-6),gid,cells,center))
    ranked.sort(key=lambda item:-item[0])
    remaining=np.minimum.accumulate([item[1] for item in reversed(ranked)])[::-1]
    chosen=[]
    self.positions=[]
    self.selected=set()
    self.stats['pruned_after_cap']=0
    for i,(_,gid,cells,center) in enumerate(ranked):
        # No future lower-score point can replace a chosen point. The cap
        # takes the first five survivors in ORIGINAL group order, not by score.
        if len(chosen)>=5 and remaining[i]>chosen[4]:
            self.stats['pruned_after_cap']=len(ranked)-i
            return
        n=len(candidates)
        yield gid,cells,center
        if len(candidates)>n:
            candidate=candidates[-1]
            if candidate['valid'] and not any(
                    math.dist(candidate['position'],p)<.20 for p in self.positions):
                self.positions.append(candidate['position'])
                self.selected.add(candidate['index'])
                chosen.append(gid)
                chosen.sort()


def common_wavefront(self,shared,routing,seed):
    # CandidateAudit lives for exactly one received snapshot. F1 detection
    # occurs before per-peer masking. Reuse only the same connected component.
    start=perf_counter()
    if not hasattr(self,'free_labels') or not np.array_equal(self.free_grid,routing):
        self.free_grid=routing.copy()
        self.free_labels,_=label(routing==0)
        self.by_component={}
    tag=self.free_labels[seed]
    if tag not in self.by_component or not tag:
        groups=fleet.adapter.CandidateAudit.wfd(self,shared,routing,seed)
        self.by_component[tag]=(groups,self.groups[self.robot],self.stats.copy())
    else:
        groups,self.groups[self.robot],stats=self.by_component[tag]
        self.stats.update(stats,detection_ms=(perf_counter()-start)*1000)
    return groups


def install():
    """Reuse both original selectors, changing only pre-ranking work."""
    if fleet.fleet_allocator.cache_info().currsize:
        raise RuntimeError('Install before constructing the first Explorer')
    adapter=fleet.adapter
    source=adapter._observation_source()
    source=source.replace("""        for group_id,cells in groups:
            center=frontier.calculate_centroid([p[0] for p in cells],[p[1] for p in cells])""",
        "        for group_id,cells,center in audit.ranked_groups(groups,r,column,candidates):")
    start=source.index('                if initial_routes:\n                    route=grid_route')
    end=source.index('        if local_data is not None and check_active_route:',start)
    # The cap and selection depend on score, validity, distance and original
    # order only. Construct expensive routes after capping, before all C0 tests.
    source=source[:start]+'''                candidates.append(candidate)
        if approach_mode:
            raw=sorted(candidates[robot_begin:],key=lambda c:c['group_id'])
            candidates[robot_begin:]=audit.budget(raw,audit.selected)
            if initial_routes:
                for candidate in candidates[robot_begin:]:
                    x,y=candidate['position']
                    target=(math.floor((y-oy)/res),math.floor((x-ox)/res))
                    route=grid_route(target,(r,column),local_predecessors,w,res,(ox,oy),robot.pose)
                    candidate['initial_route_prefix']=route_prefix(route,self.initial_route_conflicts[0])
'''+source[end:]
    fleet.FleetAudit.wfd=common_wavefront
    fleet.FleetAudit.ranked_groups=ranked_groups
    with patch.object(adapter,'_observation_source',lambda:source):
        fleet.fleet_allocator()
