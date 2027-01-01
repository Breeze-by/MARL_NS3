"""Optional experiment for a persistent isolated F1 seed after successful rescans.

Do not edit occupancy, inflation, robot poses, or the success criterion. Request a
real Nav2 relocation only when independent local observations support an escape.
"""
from math import ceil, dist, sqrt
import numpy as np
from scipy.spatial import cKDTree

from nav.fleet_frontier import merge
from nav.finish import can_turn, fresh
from nav.guard import NEAR_M
from nav.reobserve import Explorer as PreviousExplorer, short_return
from nav.traffic import GAP, HORIZON, NS, STALL, positions


def choose(i,starts,states,grids,trail):
    grid,local,origin,res=merge(grids,starts)
    own=local[f'tb{i}']
    xy=positions(starts,states)
    p=np.asarray(xy[i])
    peers=np.array([v for k,v in xy.items() if k!=i])
    if np.linalg.norm(peers-p,axis=1).min()<GAP+.10:
        return None

    d=res/sqrt(2)
    seed=tuple(np.floor((p-origin)/res).astype(int)[::-1])
    points=(np.indices(grid.shape)[::-1].transpose(1,2,0)+.5)*res+origin
    radial=np.linalg.norm(points-p,axis=2)
    # Reproduce the existing self mask for diagnosis only. A conflict must
    # be one isolated return, with two independent free readings including
    # this car's. Never treat missing data as a vote.
    suspect=(grid==100)&(radial>=.18)&(radial<=.25+2*d)
    if suspect.sum()!=1:
        return None
    cell=tuple(np.argwhere(suspect)[0])
    votes={name:int(g[cell]) for name,g in local.items()}
    if own[cell]!=0 or sorted(votes.values())!=[0,0,100]:
        return None
    conflict=points[cell]
    if dist(conflict,points[seed])>.25+d:
        return None

    # Reference only original known/free cells. Require a nontrivial exit
    # component on both maps, without deleting the suspect cell.
    def tree(blocked,offset):
        indices=np.argwhere(np.pad(blocked,1,constant_values=True))[:,::-1]
        return cKDTree((indices-.5)*res+offset)

    m=grids[i]
    raw=np.asarray(m['cells']).reshape(-1,m['width'])
    local_tree=tree(raw!=0,np.asarray(starts[i])+(m['x'],m['y']))
    shared_tree=tree(grid!=0,origin)
    if local_tree.query(p)[0]<.35+d:
        return None
    # The onset can be within the disputed cell's inflated region. The
    # route must increase its distance immediately. All other occupied or
    # unknown cells, including the exact local map boundary, remain vetoes.
    nearby=shared_tree.data[shared_tree.query_ball_point(p,1.30)]
    other=nearby[np.linalg.norm(nearby-p,axis=1)>.25+2*d]
    inside=np.linalg.norm(nearby-p,axis=1)<=.25+2*d
    if np.any(inside & (np.linalg.norm(nearby-conflict,axis=1)>1e-6) &
              (np.linalg.norm(nearby-p,axis=1)>=.18)):
        return None
    if np.any((grid<0)&(radial<.18)):
        return None

    def supported(q):
        v=q-p
        length=np.linalg.norm(v)
        if not .35<=length<=.70 or np.dot(v,p-conflict)<=0:
            return False
        samples=np.linspace(p,q,1+ceil(length/.01))
        if (local_tree.query(samples)[0].min()<.35+d+.005 or
                np.linalg.norm(samples[:,None]-peers,axis=2).min()<GAP+.105 or
                shared_tree.query(q)[0]<.35+d):
            return False
        if len(other) and np.linalg.norm(samples[:,None]-other,axis=2).min()<.25+d+.005:
            return False
        # Match the original longitudinal veto at the destination.
        return not np.any((grid==100)&(np.abs(points[:,:,0]-q[0])<=NEAR_M+d)&
                          (np.abs(points[:,:,1]-q[1])<=.18+d))

    def offer(q,source):
        return tuple(map(float,q)),dict(source=source,cell=list(map(int,cell)),votes=votes,
            conflict_m=dist(conflict,p),travel_m=dist(q,p),local_free_m=float(local_tree.query(q)[0]),
            shared_free_m=float(shared_tree.query(q)[0]),stamps=[m['stamp'] for m in grids.values()])

    last=p
    length=0.
    for old in reversed(trail):
        step=dist(old,last)
        length+=step
        if step>.13 or length>.85:
            break
        last=old
        if supported(np.asarray(old)):
            return offer(old,'reported_trail')
    # If the previous trajectory leads toward the disputed cell, choose an
    # observed nearby point instead. No projected or virtual start is used.
    possible=points[(radial>=.35)&(radial<=.70)&(grid==0)&(own==0)]
    ordered=sorted(possible,key=lambda q:(dist(q,p),-dist(q,conflict)))
    for q in ordered:
        if supported(q):
            return offer(q,'observed_free')
    return None


class Explorer(PreviousExplorer):
    """Keep sensor-blocked robots from cycling among nearby F1 candidates."""
    def __init__(self,starts):
        super().__init__(starts)
        self.block_requests={}
        self.last_block={}
        self.paused={}
        self.probed=set()
        self.probe_scan=None

    def valid(self,robot,x,y):
        # Preserve detection and actual frontier counts for a waiting robot.
        # Only its own target eligibility changes. Other cars keep working.
        return int(robot[-1]) not in self.paused and super().valid(robot,x,y)

    def capture_stall(self,t,states,pending):
        # Called on the original decision drain, before the cancel request.
        # A yielded peer or a planner abort is not a local obstacle stall.
        traffic=self.traffic
        for i,seq in traffic.canceling.items():
            s=states[i]
            prior=traffic.no_progress.get(i)
            if (prior and prior[0]==seq==pending.get(i)==s['seq'] and
                    s['status']=='active' and s.get('blocked') and not s.get('waiting')
                    and t-prior[1]>=STALL):
                self.block_requests[i]=(seq,prior[2])

    def on_cancel(self,i,seq,now):
        if not super().on_cancel(i,seq,now):
            return False
        request=self.block_requests.pop(i,None)
        if request is None or request[0]!=seq:
            return True
        xy=request[1]
        prior=self.last_block.get(i)
        self.last_block[i]=(now,xy)
        # Two confirmed 3 s stalls within the same 4 cm stationary region.
        # A target's 10 s veto expiring alone cannot authorize another attempt.
        if prior and dist(xy,prior[1])<.04 and (now-prior[0]<=15*NS or i in self.probed):
            self.paused[i]=xy
            self.traffic.log.append([now,i,'stationary_hold',seq,xy])
        return True

    def recover_stall(self,t,states,grids,pending,log,rotate,reposition):
        """Attempt once at this location, never while an allocation is in flight."""
        pos=positions(self.starts,states)
        for i,(_,origin) in list(self.last_block.items()):
            if dist(origin,pos[i])>=.10:
                self.last_block.pop(i)
                self.probed.discard(i)
                if self.paused.pop(i,None) is not None:
                    log.append([t,i,'stationary_release','displaced',pos[i]])
        if self.probe_scan is not None:
            i,seq=self.probe_scan
            s=states[i]
            if s['seq']==seq and s['status']=='succeeded' and grids[i]['stamp']>self.scan_start:
                # One new F1 attempt after a real scan, not a motion success.
                self.paused.pop(i,None)
                self.probe_scan=None
                log.append([t,i,'stationary_release','new_scan',seq])
        for i in self.paused:
            if i in pending or i in self.probed:
                continue
            # The ordinary traffic handler can still cancel the new request.
            # Don't tie up its recovery slot when another car is approaching.
            if any(j!=i and dist(pos[i],p)<GAP+2*HORIZON for j,p in pos.items()):
                continue
            goal=short_return(i,self.starts,states,grids[i],self.traffic.history[i])
            if goal and reposition:
                self.probed.add(i)
                self.attempted.add(i)
                seq=reposition(i,*goal)
                self.recent.clear()
                log.append([t,i,'stationary_return',seq,*goal])
                return True
            if rotate and can_turn(i,states,grids,self.starts):
                self.probed.add(i)
                self.scan_start=t
                self.scans[i]=rotate(i)
                self.probe_scan=(i,self.scans[i])
                self.recent.clear()
                log.append([t,i,'rescan',self.scans[i]])
                return True
        return False

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        if drain:
            self.capture_stall(t,states,pending)
        elif (self.last_block and self.job is None and not self.scans and not self.relocating
              and fresh(t,states,grids) and
              self.recover_stall(t,states,grids,pending,log,rotate,reposition)):
            return
        # Do not start a second generic recovery for an unresolved stall.
        if self.paused and not self.relocating:
            rotate=reposition=None
        reason=super().step(t,states,grids,pending,send,log,drain=drain,
                            rotate=rotate,reposition=reposition)
        if self.paused and reason in ('blocked','frontiers_exhausted'):
            log.append([t,0,'finish_evidence','unresolved_stationary_hold',self.rescanned])
            return 'blocked'
        if (reason!='blocked' or not self.rescanned or drain or pending or not rotate or not reposition
                or log[-1][3]!='disconnected_seed' or not fresh(t,states,grids)
                or any(s['status']!='succeeded' or s.get('waiting')
                       for s in states.values())):
            return reason
        for i in states:
            # A blocked stationary peer stays fixed and remains an exclusion
            # zone. Only an unblocked car is allowed to request a relocation.
            if states[i].get('blocked') or i in self.attempted or not all(
                    row['stages'][f'tb{i}'].get('free_visited')==1 and not row['frontiers']
                    and not any(row['candidates']) for _,row in self.recent):
                continue
            result=choose(i,self.starts,states,grids,self.traffic.history[i])
            if result:
                target,evidence=result
                self.attempted.add(i)
                self.recent.clear()
                log[-1][2]='return_evidence'
                seq=reposition(i,*target)
                self.relocating=(i,seq,target)
                self.arrived=None
                log.append([t,i,'seed_return',seq,*target,evidence])
                return
        return reason
