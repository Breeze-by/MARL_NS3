"""Opt-in per-car recovery while other robots are still exploring.
All F1 decisions and the final mission evidence remain with finish_refresh.
"""
from collections import deque
from math import dist

import numpy as np

from nav.finish import NS, fresh
from nav.finish_refresh import Explorer as RefreshExplorer
from nav.free_traffic import SPACING
from nav.seed_recovery import choose
from nav.traffic import GAP, HORIZON, positions


def peer_clear(i,p,q,pos,paths):
    """Distance from the proposed segment to live peer positions and path samples."""
    if not paths:
        return None
    delta=np.subtract(q,p)
    closest=float('inf')
    for j,center in pos.items():
        if i==j:
            continue
        if dist(p,center)<GAP+2*HORIZON:
            return None
        route=np.vstack((center,paths[j])) if j in paths else np.asarray([center])
        offset=route-p
        u=np.clip((offset@delta)/(delta@delta),0.,1.)
        clearance=float(np.linalg.norm(offset-u[:,None]*delta,axis=1).min())
        closest=min(closest,clearance)
    # Reserve both 10 cm arrival tolerances and the nearest sample uncertainty.
    return closest if closest>=GAP+.20+SPACING/2 else None


class Explorer(RefreshExplorer):
    def __init__(self,starts):
        super().__init__(starts)
        self.early_owner=None
        self.trails={}
        self.evidence=deque(maxlen=6)

    def compute(self,now,states,grids,expected):
        row,finished,goals=super().compute(now,states,grids,expected)
        # This runs on the existing worker. No shared traffic history is read
        # here: step took a copy before the regular decision was submitted.
        if goals or not fresh(now,states,grids) or not any(s['status']=='active' for s in states.values()):
            return row,finished,goals
        for i,s in sorted(states.items()):
            name=f'tb{i}'
            stage=row['stages'][name]
            if (i in self.attempted or i in self.paused or s['status']!='succeeded'
                    or self.alloc.robots[name].last_status!='succeeded'
                    or s.get('waiting') or s.get('blocked') or not s.get('uuid')
                    or row['choices'][i-1]!=-2 or row['candidates'][i-1]
                    or stage.get('free_visited')!=1 or stage['retained']):
                continue
            found=choose(i,self.starts,states,grids,self.trails.get(i,()))
            if found:
                target,facts=found
                # Shared array extents may change, so compare metric cell IDs.
                r,c=facts['cell']
                res=grids[i]['res']
                cell=(round(self.origin[0]/res)+c,round(self.origin[1]/res)+r)
                row['seed_probe']=dict(car=i,seq=s['seq'],uuid=s['uuid'],cell=cell,
                    center=positions(self.starts,states)[i],target=target,facts=facts)
            break
        return row,finished,goals

    def record(self,slot,row):
        probe=row.get('seed_probe')
        if probe is None:
            self.evidence.clear()
            return False
        if self.evidence:
            start=self.evidence[0][1]
            last,prior=self.evidence[-1]
            if (slot-last>=2*NS or any(probe[k]!=start[k] for k in ('car','seq','uuid','cell','target'))
                or probe['facts']['votes']!=start['facts']['votes']
                or dist(probe['center'],start['center'])>.05
                or not all(b>a for a,b in zip(prior['facts']['stamps'],probe['facts']['stamps']))):
                self.evidence.clear()
        self.evidence.append((slot,probe))
        return len(self.evidence)==6 and slot-self.evidence[0][0]>=5*NS

    def launch_early(self,t,states,grids,pending,log,reposition):
        slot,probe=self.evidence[-1]
        i=probe['car']
        s=states[i]
        if (i in pending or i in self.issued or i in self.attempted or self.traffic.canceling or
            self.paused or self.scans or self.relocating or self.refresh or self.job is not None or
            t-slot>=NS or not fresh(t,states,grids) or any(
                a.get('blocked') or a.get('waiting') or a.get('hold') is not None for a in states.values())
            or s['status']!='succeeded' or (s['seq'],s['uuid'])!=(probe['seq'],probe['uuid']) or
            [m['stamp'] for m in grids.values()]!=probe['facts']['stamps']):
            return
        pos=positions(self.starts,states)
        if dist(pos[i],probe['center'])>.01 or self.traffic.now!=t:
            return
        target=probe['target']
        margin=peer_clear(i,pos[i],target,pos,self.traffic.paths(states))
        if margin is None:
            return
        first=self.evidence[0][0]
        self.evidence.clear()
        self.recent.clear()
        self.empty_views.clear()
        self.attempted.add(i)
        # Dispatch recognizes this marker and sends a normal Nav2 target
        # without occupying its global cancellation/retreat slot.
        self.early_owner=(i,None)
        seq=reposition(i,*target)
        self.early_owner=(i,seq)
        self.relocating=(i,seq,target)
        self.watch=t,pos[i]
        self.arrived=None
        log.append([t,i,'early_seed_return',seq,*target,dict(first_ns=first,last_ns=slot,
                   peer_clearance_m=margin,**probe['facts'])])

    def on_cancel(self,i,seq,now):
        if self.early_owner==(i,seq):
            self.traffic.log.append([now,i,'early_seed_canceled',seq])
            self.early_owner=self.relocating=None
            self.recent.clear()
            self.evidence.clear()
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        if self.early_owner:
            # No F1 worker is outstanding. Dispatch must process cancellation
            # of this car or a peer before any completion or scan callbacks.
            if drain:
                return
            i,seq=self.early_owner
            s=states[i]
            before,anchor=self.watch
            if s['seq']!=seq or s['status']=='pending':
                if t-before>=12*NS:
                    return 'early_return_no_ack'
                return
            if s['status']=='active':
                p=positions(self.starts,states)[i]
                if s.get('waiting') or dist(p,anchor)>=.04:
                    self.watch=t,p
                elif t-before>=12*NS and dist(p,self.relocating[2])>.10:
                    if i not in self.traffic.canceling:
                        self.traffic.canceling[i]=seq
                        log.append([t,i,'return_no_progress',seq,before,p])
                return
            if pending.get(i)!=seq:
                raise ValueError('Early reposition lost its original request owner')
            del pending[i]
            log.append([t,i,'retreat_result',seq,s['status']])
            self.early_owner=None
            # reobserve checks success, measured error and a newer local map
            # before sending a real scan. Never map a cancellation to success.
        if drain and self.relocating:
            return
        if self.job is None and not drain and t>=self.next:
            self.trails={i:tuple(path) for i,path in self.traffic.history.items()}
        offset=len(log)
        reason=super().step(t,states,grids,pending,send,log,drain=drain,
                            rotate=rotate,reposition=reposition)
        if reason or drain or not rotate or not reposition:
            return reason
        for e in log[offset:]:
            if e[2]=='decision' and self.record(e[0],e[3]):
                self.launch_early(t,states,grids,pending,log,reposition)
