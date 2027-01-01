"""HQ coordination using only delivered odometry, plans and (for retreat) local maps."""
from collections import deque
from itertools import combinations
import math

NS = 10**9
GAP = .80  # centre spacing: 0.50 m lidar gate plus shell, sampling and braking margin
HORIZON = .90
STALL = 3*NS


def positions(starts, states):
    return {i: (starts[i][0]+s['x'], starts[i][1]+s['y']) for i,s in states.items()}


def ahead(start, state):
    """Resample the remaining local path, including sparse plans and already driven prefixes."""
    a,b = start
    p = state['x'],state['y']
    points = state.get('path') or []
    if not points:
        return []
    best = math.inf
    index = 0
    for k,(v,w) in enumerate(zip(points,points[1:])):
        dx,dy = w[0]-v[0], w[1]-v[1]
        n = dx*dx+dy*dy
        if not n:
            continue
        t = max(0., min(1., ((p[0]-v[0])*dx+(p[1]-v[1])*dy)/n))
        distance = math.dist(p,(v[0]+t*dx,v[1]+t*dy))
        if distance < best:
            best,index = distance,k+1
    path = []
    left = HORIZON
    for q in points[index:]:
        length = math.dist(p,q)
        if length:
            step = min(length,left)
            count = math.ceil(step/.05)
            for j in range(1,count+1):
                t = step*j/(count*length)
                path.append((a+p[0]+t*(q[0]-p[0]), b+p[1]+t*(q[1]-p[1])))
            left -= step
            if left<=0:
                break
        p = q
    return path


def enters(path, origin, peer):
    """A vehicle already inside the buffer can clear it on a diverging path."""
    dist = math.dist(origin,peer)
    minimum = min(math.dist(p,peer) for p in path)
    if dist<GAP:
        return dist<.60 or minimum<dist-.005 or math.dist(path[-1],peer)<dist+.03
    return minimum<GAP


class Traffic:
    def __init__(self,starts):
        self.starts = starts
        self.history = {i:deque(maxlen=55) for i in starts}
        self.blocked = {}
        self.no_progress = {}
        self.canceling = {}
        self.now = 0

    def update(self,now_ns,states):
        self.now = now_ns
        active = {i for i,s in states.items() if s['status']=='active' and not s.get('fault')}
        if self.starts.keys()!=states.keys() or any(
                s.get('fault') or not 0<=now_ns-s['stamp']<400_000_000 for s in states.values()):
            self.blocked.clear()
            return {i:'wait' for i in active if not states[i].get('waiting')}
        pos = positions(self.starts,states)
        for i,trail in self.history.items():
            if not trail or math.dist(trail[-1],pos[i])>=.04:
                trail.append(pos[i])
        paths = {i:ahead(self.starts[i],s) if i in active else [] for i,s in states.items()}
        self.canceling = {i:q for i,q in self.canceling.items() if i in active and states[i]['seq']==q}
        waiting = set()
        conflicts = {}
        for i,j in combinations(sorted(states),2):
            pair = i,j
            dist = math.dist(pos[i],pos[j])
            if not (i in active or j in active) or dist>GAP+2*HORIZON:
                continue
            # A stationary car still occupies space after task completion.
            yielders = {k for k,l in ((i,j),(j,i)) if paths[k] and enters(paths[k],pos[k],pos[l])}
            if not yielders and paths[i] and paths[j] and dist>=GAP and any(
                    math.dist(u,v)<GAP for u in paths[i] for v in paths[j]):
                # Keep the same priority during replanning. An earlier goal goes first.
                yielders.add(max(pair,key=lambda k:(states[k]['seq'],k)))
            # A missed or empty replan is not evidence of clearance. Keep a
            # previously held car back until it has a route or its peer leaves.
            for k in pair:
                if k in active and not paths[k] and (
                        dist<GAP or (states[k].get('waiting') and dist<GAP+HORIZON)):
                    yielders.add(k)
            if not yielders:
                continue
            waiting.update(yielders)
            # Completion is a new coordination state even when seq is unchanged.
            # Give a canceled peer time to receive a new route before canceling the other.
            seqs = tuple((states[k]['seq'], states[k]['status']) for k in pair)
            poses = [(pos[k],states[k]['yaw']) for k in pair]
            prior = self.blocked.get(pair)
            if prior is None or seqs!=prior[0] or any(
                    math.dist(x,y)>=.04 or abs(math.remainder(a-b,2*math.pi))>=.25
                    for (x,a),(y,b) in zip(poses,prior[2])):
                prior = seqs,now_ns,poses
            conflicts[pair] = prior
            if now_ns-prior[1]>=STALL and not self.canceling:
                # Break only one dependency. Keep the other car held until actual clearance.
                k = max(yielders,key=lambda k:(states[k]['seq'],k))
                self.canceling[k] = states[k]['seq']
        self.blocked = conflicts
        # A car can be trapped at a corner without a neighbour in the aisle.
        # Stop sending the same goal into an occupied swept area.
        for i,s in states.items():
            if i not in active or not s.get('blocked') or s.get('waiting'):
                self.no_progress.pop(i,None)
                continue
            first=self.no_progress.get(i)
            if first is None or first[0]!=s['seq'] or math.dist(pos[i],first[2])>=.04:
                self.no_progress[i]=(s['seq'],now_ns,pos[i])
            elif now_ns-first[1]>=STALL and not self.canceling:
                self.canceling[i]=s['seq']
        commands = {}
        for i in sorted(active):
            if i in self.canceling:
                commands[i]='cancel'
            elif (i in waiting) != bool(states[i].get('waiting')):
                commands[i]='wait' if i in waiting else 'go'
        return commands

    def retreat(self,i,states,grids):
        """Suggest an observed free point behind the car, in the common frame. Never drive it."""
        grid = grids.get(i)
        if (not grid or not 0<=self.now-grid['stamp']<2*NS or
                states.keys()!=self.starts.keys() or any(
                s.get('fault') or not 0<=self.now-s['stamp']<400_000_000 for s in states.values())):
            return None
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        pos = positions(self.starts,states)
        peers = [p for j,p in pos.items() if j!=i]
        base = min(math.dist(pos[i],p) for p in peers)
        res=grid['res']
        cells=np.asarray(grid['cells']).reshape(-1,grid['width'])
        clearance=distance_transform_edt(np.pad(cells==0,1))*res
        a,b=self.starts[i]
        previous=pos[i]
        candidate=None
        for q in reversed(self.history[i]):
            if math.dist(previous,q)>.13:  # no retreat across a pose jump
                break
            r=math.floor((q[1]-b-grid['y'])/res)
            c=math.floor((q[0]-a-grid['x'])/res)
            gap=min(math.dist(q,p) for p in peers)
            if (not (0<=r<cells.shape[0] and 0<=c<cells.shape[1]) or
                    clearance[r+1,c+1]<.30+res or gap<.70):
                break
            if math.dist(q,pos[i])>=.45 and gap>=max(GAP,base+.25):
                candidate=q
                if math.dist(q,pos[i])>=.90:
                    break
            previous=q
        return candidate
