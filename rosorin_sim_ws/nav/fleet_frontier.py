"""Receive-only three-robot F1+A2 exploration. No world dimensions or truth."""
from concurrent.futures import ThreadPoolExecutor
from collections import deque
from functools import lru_cache
import math
from unittest.mock import patch
import numpy as np
from scipy.ndimage import maximum_filter
import allocator_fast
from nav.explore import (Allocator, adapter, candidate_costmap_scope,
                         route_admission, select_joint)
from nav.guard import NEAR_M
from tools.exp05.assignment import supercover
from multi_robot_exploration.allocation import route_prefix


class FleetAudit(adapter.CandidateAudit):
    """Keep F1 boundaries; if a boundary is too close, stand back on its known side."""
    observation_radius=.35

    def points(self,group,cells,center,shared_free,free,metadata,shared_costs,local_costs,
               shared_grid,local_grid,admissible,position):
        if shared_free and not free:
            # Check only an observed, locally reachable boundary. The original
            # bridge to a locally unknown edge is handled by F1 before this hook.
            visible=[p for p in shared_free if p in local_costs and local_grid[p]==0]
            if visible:
                source=min(visible,key=lambda p: ((p[0]-center[0])**2+(p[1]-center[1])**2,p))
                r,c=source
                h,w=shared_grid.shape
                for dr,dc in retreat_offsets(self.resolution,self.observation_radius):
                    q=(r+dr,c+dc)
                    if not (0<=q[0]<h and 0<=q[1]<w and q in shared_costs and admissible(q)):
                        continue
                    # No view through a wall or unknown side of a corner.
                    if any(self.grid[p]!=0 or local_grid[p]!=0 for p in supercover(q,source)):
                        continue
                    free=[q]
                    metadata=dict(kind='approach',shared_frontier_position=position(source),
                                  remaining_shared_path_m=math.hypot(dr,dc)*self.resolution,
                                  unknown_boundary_cells=())
                    break
        return super().points(group,cells,center,shared_free,free,metadata,shared_costs,
                              local_costs,shared_grid,local_grid,admissible,position)


@lru_cache(maxsize=2)
def retreat_offsets(res,distance=.35):
    radius=math.floor(distance/res+1e-5)
    return sorted(((r,c) for r in range(-radius,radius+1) for c in range(-radius,radius+1)
                   if 0<r*r+c*c<=radius*radius),key=lambda p:p[0]**2+p[1]**2)


@lru_cache(maxsize=1)
def fleet_allocator():
    class FleetAllocator(Allocator):
        pass
    route_admission.install_allocator(FleetAllocator)
    with patch.object(adapter,'CandidateAudit',FleetAudit), patch.object(adapter,'install_allocator',adapter.install_allocator):
        # The fast adapter wraps the installed F1 entry. Retain the project
        # installer as its delegate rather than replacing the base allocator.
        allocator_fast.install()
        adapter.install_allocator(FleetAllocator,'F1')
    # The stock comparison tests every segment pair. Collapse only collinear
    # runs on the same ray in this class's generated F1 observation.
    FleetAllocator.get_observation.__wrapped__.__globals__['route_prefix']=compact_prefix
    return FleetAllocator


def compact_prefix(path,length):
    points=[]
    for p in route_prefix(path,length):
        if len(points)>=2:
            a,b=points[-2:]
            dx,dy=b[0]-a[0],b[1]-a[1]
            ux,uy=p[0]-b[0],p[1]-b[1]
            if dx*ux+dy*uy>0 and abs(dx*uy-dy*ux)<1e-14:
                points.pop()
        points.append(p)
    return tuple(points)


def merge(grids,starts):
    # Known startup translations with zero yaw. The map extent grows with
    # received SLAM grids; unknown observations never erase known cells.
    res=grids[1]['res']
    inputs=[]
    for i,m in grids.items():
        x,y=starts[i]
        a=np.asarray(m['cells'],dtype=np.int16).reshape(-1,m['width'])
        inputs.append((i,round((x+m['x'])/res),round((y+m['y'])/res),a))
    left=min(x for _,x,_,_ in inputs)
    bottom=min(y for _,_,y,_ in inputs)
    width=max(x+a.shape[1] for _,x,_,a in inputs)-left
    height=max(y+a.shape[0] for _,_,y,a in inputs)-bottom
    local={}
    for i,x,y,a in inputs:
        m=np.full((height,width),-1,dtype=np.int16)
        m[y-bottom:y-bottom+a.shape[0],x-left:x-left+a.shape[1]]=a
        local[f'tb{i}']=m
    return np.maximum.reduce(list(local.values())),local,(left*res,bottom*res),res


class Explorer:
    def __init__(self,starts):
        self.starts=starts
        self.recent=deque(maxlen=6)
        self.next=0
        self.worker=ThreadPoolExecutor(max_workers=1)
        self.job=None
        self.taboo={}
        self.issued={}
        self.alloc=fleet_allocator()(candidate_mode='rl04_approach_v2',
            # Busy robots keep their assigned goals and peer exclusion zones.
            # Only idle robots can accept a new goal on this decision.
            local_navigation_grid=lambda robot,m:self.local[robot] if self.alloc.robots[robot].state=='idle' else None,
            local_goal_valid=self.valid,navigation_path_budget_m=23.4,navigation_goal_tolerance_m=.1)
        self.alloc.initial_route_conflicts=(1.5,.75)
        # The initial route check already covers all three idle robots.
        self.alloc.room_coordination_active=lambda:bool(self.alloc.history) or any(
            r.state!='idle' for r in self.alloc.robots.values())
        self.alloc.self_body_route_exclusion=self.alloc.planner_goal_admissibility=True
        self.alloc.peer_routing_mask=lambda robot,m:self.peer_zones[robot]

    def valid(self,robot,x,y):
        m=self.grids[int(robot[-1])]
        a,b=self.starts[int(robot[-1])]
        c=math.floor((x-a-m['x'])/m['res'])
        r=math.floor((y-b-m['y'])/m['res'])
        i=math.floor((y-self.origin[1])/m['res'])
        j=math.floor((x-self.origin[0])/m['res'])
        return (not self.obstacle[i,j] and
                0<=c<m['width'] and 0<=r<len(m['cells'])//m['width']
                and m['cells'][r*m['width']+c]==0
                and math.dist((x,y),self.alloc.robots[robot].pose[:2])>.15
                and not any(math.dist((x,y),p)<.5 for p in self.taboo.get(robot,())))

    def compute(self,now,states,grids,expected):
        self.grids=grids
        grid,self.local,origin,res=merge(grids,self.starts)
        # Peer observations can mark an occupied return at the robot's
        # own lidar housing. Restore only confirmed self-free footprint cells.
        zones={}
        r,c=np.ogrid[:grid.shape[0],:grid.shape[1]]
        for i,s in states.items():
            x,y=self.starts[i]
            d2=((c+.5)*res+origin[0]-x-s['x'])**2+((r+.5)*res+origin[1]-y-s['y'])**2
            # Cover the circumscribed body, including wheels. Never override
            # local occupied or unknown space. Other cars must still yield.
            grid[(d2<.18**2) & (self.local[f'tb{i}']==0)]=0
            zones[f'tb{i}']=d2<(NEAR_M+.15)**2
        self.peer_zones={key:np.logical_or.reduce([v for k,v in zones.items() if k!=key])
                         for key in zones}
        self.origin=origin
        # Fleet goals have identity orientation. At the endpoint keep the
        # longitudinal stop strip and the original .25 m radial costmap.
        half_x=math.ceil(NEAR_M/res)
        half_y=math.ceil(.18/res)
        self.obstacle=maximum_filter(grid==100,size=(2*half_y+1,2*half_x+1),mode='constant')
        a=self.alloc
        a.tick(now/1e9)
        a.update_map(grid,res,origin,min(g['stamp'] for g in grids.values())/1e9)
        finished=[]
        for i,s in states.items():
            key=f'tb{i}'
            x,y=self.starts[i]
            a.update_robot(key,(x+s['x'],y+s['y'],s['yaw']),s['stamp']/1e9,(0.,0.,0.))
            car=a.robots[key]
            if i in expected and expected[i]==s['seq'] and s['status']!='pending':
                if car.state=='pending' and s['status']!='rejected':
                    a.accepted(key,car.token,s['uuid'])
                if s['status']!='active':
                    a.finish(key,car.token,s['status'])
                    finished.append(i)
        self.taboo={key:[r['target'] for r in a.history if r['robot']==key and
                    r['status'] in ('canceled','aborted','rejected') and a.now-r['sim']<10.]
                    for key in a.robots}
        # Detect the original F1 frontiers, reject close targets in valid().
        with candidate_costmap_scope(.25):
            obs=a.get_observation()
            decision,_=select_joint(obs,'A2')
            goals,rejections=a.apply(obs,decision)
        if rejections:
            raise RuntimeError(rejections)
        retained=sum(r['retained'] for r in a.exp04_audit.robots.values())
        count=int(np.count_nonzero(grid>=0))
        idle=all(obs['wait_mask']) and not goals
        ready=bool(a.history) and all(r.last_status in (None,'succeeded') for r in a.robots.values())
        row=dict(known=count,frontiers=retained,idle=idle,success=ready,
                 candidates=list(obs['valid_counts']),frontiers_for_idle_only=True,
                 stages=a.exp04_audit.robots,
                 youngest=min(m['stamp'] for m in grids.values()),choices=list(decision.choices))
        return row,finished,goals

    def on_cancel(self,i,seq,now):
        """Called only on a matching terminal cancellation from the vehicle."""
        if self.job is not None:
            return False
        key=f'tb{i}'
        car=self.alloc.robots[key]
        if self.issued.get(i)!=seq or car.state=='idle':
            raise ValueError('Cancellation does not match a live exploration goal')
        self.alloc.tick(now/1e9)
        self.alloc.finish(key,car.token,'canceled')
        del self.issued[i]
        self.recent.clear()
        return True

    def step(self,t,states,grids,pending,send,log,*,drain=False):
        if self.job is not None:
            if not self.job.done():
                return
            row,finished,goals=self.job.result()
            self.job=None
            log.append([self.slot,0,'decision',row,t-self.slot])
            if t-self.slot>=10**9:
                return 'decision_late'
            for i in finished:
                del pending[i]
                self.issued.pop(i,None)
            for robot,((x,y),_) in goals.items():
                i=int(robot[-1])
                send(i,x,y)
                self.issued[i]=pending[i]
            if not row['idle'] or pending:
                self.recent.clear()
            else:
                self.recent.append((self.slot,row))
                rows=[r for _,r in self.recent]
                if (len(rows)==6 and self.slot-self.recent[0][0]>=5e9 and
                        rows[0]['youngest']<row['youngest'] and
                        max(r['known'] for r in rows)-min(r['known'] for r in rows)<=8):
                    if row['success'] and not any(r['frontiers'] for r in rows):
                        return 'frontiers_exhausted'
                    return 'blocked'
        if not drain and t>=self.next:
            if any(not 0<=t-m['stamp']<2e9 for m in grids.values()):
                self.recent.clear()
                return
            self.slot=t
            self.next=t+10**9
            self.job=self.worker.submit(self.compute,t,states.copy(),grids.copy(),pending.copy())
