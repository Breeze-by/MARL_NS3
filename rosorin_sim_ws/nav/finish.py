"""Deployment stop evidence and a bounded, acknowledged re-observation.
All inputs are delivered SLAM grids and car reports. No evaluator access.
"""
from math import dist, floor, hypot

from nav.fleet_frontier import Explorer as FrontierExplorer
from nav.traffic import GAP, positions

NS=10**9
TURN_RADIUS=.25


def rotation_envelope():
    import json
    from drive.model import BASE
    from nav.configure import FOOTPRINT,FLEET_PADDING
    return max(hypot(abs(x+BASE[0])+FLEET_PADDING,abs(y+BASE[1])+FLEET_PADDING)
               for x,y in json.loads(FOOTPRINT))


def fresh(t,states,grids):
    return (states.keys()==grids.keys()=={1,2,3} and
            all(s['ready'] and not s['fault'] and 0<=t-s['stamp']<400_000_000
                for s in states.values()) and
            all(0<=t-m['stamp']<2*NS for m in grids.values()))


def can_turn(i,states,grids,starts):
    # A scan is a real in-place Nav2 action. Require an observed free disk
    # larger than the rotation trip radius, plus the normal inter-car spacing.
    xy=positions(starts,states)
    if any(dist(xy[i],p)<GAP for j,p in xy.items() if j!=i):
        return False
    s,m=states[i],grids[i]
    x,y=s['x']-m['x'],s['y']-m['y']
    res,w=m['res'],m['width']
    h=len(m['cells'])//w
    radius=TURN_RADIUS+res/2**.5
    for r in range(floor((y-radius)/res),floor((y+radius)/res)+1):
        for c in range(floor((x-radius)/res),floor((x+radius)/res)+1):
            if hypot((c+.5)*res-x,(r+.5)*res-y)<=radius:
                if not (0<=c<w and 0<=r<h and m['cells'][r*w+c]==0):
                    return False
    return True


class Explorer(FrontierExplorer):
    def __init__(self,starts):
        super().__init__(starts)
        self.scans={}
        self.rescanned=False

    def compute(self,now,states,grids,expected):
        row,finished,goals=super().compute(now,states,grids,expected)
        row.update(map_stamps=[grids[i]['stamp'] for i in sorted(grids)],
                   stationary_poses=[[s['x'],s['y']] for _,s in sorted(states.items())],
                   idle_confirmed=fresh(now,states,grids) and all(
                       s['status'] not in ('active','pending') for s in states.values()),
                   connected=all(r.get('free_visited',0)>1 for r in row['stages'].values()))
        if goals:
            self.rescanned=False
        return row,finished,goals

    def check_scans(self,t,states,grids,log):
        # Dispatch has no outstanding exploration goals at this point. Do not
        # consume a pre-scan terminal status or send two commands to one car.
        for i,seq in list(self.scans.items()):
            s=states[i]
            if s['seq']==seq and s['status']=='succeeded':
                log.append([t,i,'rescan_result',seq,'succeeded'])
                del self.scans[i]
            elif (s['seq']>seq or (s['seq']==seq and s['status'] in ('canceled','aborted','rejected'))
                  or t-self.scan_start>10*NS):
                log.append([t,i,'rescan_result',seq,s['status'] if s['seq']==seq else 'missing'])
                return 'scan_failed'
        if not self.scans:
            self.rescanned=True
            self.recent.clear()
            self.next=t
        return None

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None):
        if self.scans:
            return self.check_scans(t,states,grids,log)
        reason=super().step(t,states,grids,pending,send,log,drain=drain)
        if reason not in ('frontiers_exhausted','blocked'):
            return reason
        if drain or pending or not fresh(t,states,grids):
            self.recent.clear()
            return
        rows=[r for _,r in self.recent]
        # The base requires six idle decisions spanning at least five seconds,
        # no new dispatch and <=8 cells known-count spread. Check every car.
        stable=(all(r['idle_confirmed'] for r in rows)
                and all(b>a for a,b in zip(rows[0]['map_stamps'],rows[-1]['map_stamps']))
                and all(dist(a,b)<=.05 for r in rows
                        for a,b in zip(rows[0]['stationary_poses'],r['stationary_poses'])))
        if not stable or any(s['status'] in ('pending','active') for s in states.values()):
            self.recent.clear()
            return
        exhausted=all(r['connected'] and not r['frontiers'] and not any(r['candidates']) for r in rows)
        confirmed=all(s['status']=='succeeded' and not s.get('waiting') and not s.get('blocked')
                      for s in states.values())
        reached=any(r['status']=='succeeded' for r in self.alloc.history)
        if exhausted and confirmed and reached:
            log.append([t,0,'finish_evidence','observed_empty',self.rescanned])
            return 'frontiers_exhausted'
        if not self.rescanned and rotate:
            # An older failed task is not evidence that the map is complete.
            # Ask for another view before trying F1 again; never clear history.
            targets=[i for i,s in states.items() if not exhausted or
                     s['status']!='succeeded' or s.get('waiting') or s.get('blocked')]
            for i in targets:
                if can_turn(i,states,grids,self.starts):
                    seq=rotate(i)
                    self.scans[i]=seq
                    log.append([t,i,'rescan',seq])
            if self.scans:
                self.scan_start=t
                self.recent.clear()
                return
        # Let the existing temporary cancellation veto expire before declaring
        # that remaining frontiers have no admissible approach.
        if not exhausted and any(self.taboo.values()):
            return
        cause=('unconfirmed_terminal' if exhausted else
               'disconnected_seed' if not all(r['connected'] for r in rows) else 'no_admissible_view')
        log.append([t,0,'finish_evidence',cause,self.rescanned])
        return 'blocked'
