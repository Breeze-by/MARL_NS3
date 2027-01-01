"""Early yielding for ordinary exploration. Only decoded HQ receipts enter this module."""
from itertools import combinations
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

from nav.recovery import Traffic as Recovery
from nav.traffic import GAP, HORIZON, NS, positions

SPACING=.05


def route(start,s):
    """Trim completed segments and resample the received path in the shared frame."""
    q=np.asarray(s['path'],dtype=float)
    p=np.array((s['x'],s['y']))
    d=np.diff(q,axis=0)
    lengths=np.einsum('ij,ij->i',d,d)
    if not np.any(lengths):
        return None
    t=np.clip(np.einsum('ij,ij->i',p-q[:-1],d)/np.where(lengths,lengths,1.),0,1)
    nearest=q[:-1]+d*t[:,None]
    gaps=np.linalg.norm(nearest-p,axis=1)
    k=gaps.argmin()
    if gaps[k]>.35:
        return None
    points=np.vstack([p,q[k+1:]])+start
    arclength=np.r_[0.,np.linalg.norm(np.diff(points,axis=0),axis=1).cumsum()]
    if arclength[-1]<SPACING:
        return None
    at=np.linspace(0.,arclength[-1],math.ceil(arclength[-1]/SPACING)+1)
    return np.column_stack([np.interp(at,arclength,v) for v in points.T])


def opposing(a,b):
    """Require a sustained opposing overlap ahead, not just a crossing or parallel lanes."""
    a,b=a[:91],b[:91]
    distance,index=cKDTree(b).query(a)
    da,db=np.gradient(a,axis=0),np.gradient(b,axis=0)[index]
    dot=np.einsum('ij,ij->i',da,db)
    valid=(distance<.50)&(dot<-.8*np.linalg.norm(da,axis=1)*np.linalg.norm(db,axis=1))
    hits=np.flatnonzero(valid)
    if len(hits)<11:
        return None
    for run in np.split(hits,np.flatnonzero(np.diff(hits)>1)+1):
        if len(run)<11:
            continue
        k=int(run[len(run)//2])
        if min(k,index[k])<20:
            continue
        axis=da[k]-db[k]
        return axis/np.linalg.norm(axis),float(distance[run].min())
    return None


def parking(i,axis,starts,pos,paths,grid):
    """Screen both sides in the conflict's tangent frame, using known free space only."""
    res=grid['res']
    cells=np.asarray(grid['cells']).reshape(-1,grid['width'])
    free=distance_transform_edt(np.pad(cells==0,1))[1:-1,1:-1]*res
    origin=np.array(starts[i])+(grid['x'],grid['y'])
    p=np.array(pos[i])
    others=cKDTree(np.vstack([paths.get(k,[xy]) for k,xy in pos.items() if k!=i]))
    normal=np.array((-axis[1],axis[0]))
    options=[]
    for side in (-1,1):
        for back in (0.,.35,.70):
            for lateral in (1.2,1.5):
                end=p+side*lateral*normal-back*axis
                lane=np.linspace(p,end,1+math.ceil(math.dist(p,end)/(.5*res)))
                c,r=np.floor((lane-origin)/res).astype(int).T
                if r.min()<0 or c.min()<0 or r.max()>=cells.shape[0] or c.max()>=cells.shape[1]:
                    continue
                available=free[r,c]
                if available.min()<.30+res or available[-1]<.55:
                    continue
                peer=float(others.query(lane)[0].min())
                if peer<GAP+res+SPACING/2:
                    continue
                point=tuple(map(float,end))
                quality=(min(float(available.min()),.75),min(peer,1.5),-math.dist(p,end))
                options.append((quality,point,float(available.min()),peer))
    return max(options,default=None)


class Traffic(Recovery):
    def __init__(self,starts):
        super().__init__(starts)
        self.early=None
        self.observed=None
        self.next_check=0
        self.goals={}
        self.cursor=0

    def observe(self,now,states,grids,pending,log):
        self.observed=now
        self.grids,self.pending,self.log=grids,pending,log
        for t,i,kind,*args in log[self.cursor:]:
            if kind=='sent':
                self.goals[i]=(args[0],t,args[1:3])
        self.cursor=len(log)

    def paths(self,states):
        if states.keys()!=self.starts.keys():
            return None
        paths={}
        for i,s in states.items():
            if (s.get('fault') or not s['ready'] or not 0<=self.now-s['stamp']<400_000_000
                    or s['status']=='pending'):
                return None
            if s['status']!='active':
                continue
            stamp=s.get('plan_stamp')
            if (self.pending.get(i)!=s['seq'] or not s.get('path') or stamp is None
                    or not 0<=self.now-stamp<1_500_000_000):
                return None
            path=route(self.starts[i],s)
            if path is None:
                return None
            if i in self.goals:
                seq,sent,target=self.goals[i]
                if seq!=s['seq'] or stamp<sent or math.dist(path[-1],target)>.15:
                    return None
            paths[i]=path
        return paths

    def update(self,now_ns,states):
        commands=super().update(now_ns,states)
        if self.early:
            i,seq,_,_,_=self.early
            if i in states and (states[i]['seq']!=seq or states[i]['status'] not in ('active','canceled')):
                self.early=None
        if (self.observed!=now_ns or self.early or self.escape or self.canceling or commands
                or now_ns<self.next_check or any(s.get('waiting') for s in states.values())):
            return commands
        self.next_check=now_ns+250_000_000
        paths=self.paths(states)
        if not paths:
            return commands
        pos=positions(self.starts,states)
        options=[]
        for a,b in combinations(sorted(paths),2):
            if math.dist(pos[a],pos[b])<=GAP+2*HORIZON:
                continue  # retain the original short-range coordinator
            conflict=opposing(paths[a],paths[b])
            if conflict is None:
                continue
            axis,miss=conflict
            for i,j,direction in ((a,b,axis),(b,a,-axis)):
                grid=self.grids.get(i)
                if not grid or not 0<=now_ns-grid['stamp']<2*NS:
                    continue
                found=parking(i,direction,self.starts,pos,paths,grid)
                if found:
                    rank,point,width,peer=found
                    options.append((rank,states[i]['seq'],i,j,direction,point,width,peer,miss))
        if options:
            _,seq,i,j,axis,point,width,peer,miss=max(options,key=lambda v:v[:3])
            self.early=(i,seq,j,states[j]['seq'],axis)
            self.canceling[i]=seq
            commands[i]='cancel'
            self.log.append([now_ns,i,'early_conflict',seq,j,states[j]['seq'],dict(
                path_gap_m=miss,side=point,clearance_m=width,peer_m=peer,
                plans=[states[k]['plan_stamp'] for k in (i,j)],map_stamp=self.grids[i]['stamp'])])
        return commands

    def retreat(self,i,states,grids):
        if not self.early or i!=self.early[0]:
            return super().retreat(i,states,grids)
        _,seq,j,peer_seq,axis=self.early
        self.early=None
        if states[i]['seq']!=seq or states[i]['status']!='canceled':
            return None
        paths=self.paths(states)
        grid=grids.get(i)
        if (paths and j in paths and states[j]['seq']==peer_seq and grid
                and 0<=self.now-grid['stamp']<2*NS):
            option=parking(i,axis,self.starts,positions(self.starts,states),paths,grid)
            if option:
                _,point,width,peer=option
                self.escape=(i,seq)
                self.log.append([self.now,i,'early_side',seq,j,dict(
                    point=point,clearance_m=width,peer_m=peer,map_stamp=grid['stamp'])])
                return point
        self.log.append([self.now,i,'early_unavailable',seq,j])
        return None
