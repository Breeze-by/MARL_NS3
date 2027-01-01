"""Post-stop encounter audit. No ROS, online inputs, controller calls or live polling.

Run from rosorin_sim_ws with python3 -B -m nav.campaign_traffic FOLDER ...
The ledger records car receipts. It does not identify which peer caused a wait.
Two sustained waits are evidence of a possible interlock, not a causal proof.
"""
from collections import Counter
from itertools import combinations, product
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from nav.configure import FOOTPRINT

NS = 10**9
MAX_GAP = 100_000_000
NEAR = 1.0
SPEED = .05
STALL = 3*NS
REACH = 2.60  # traffic.GAP + twice traffic.HORIZON in this campaign
CARS = (1,2,3)
TERMINAL = ('succeeded','canceled','aborted','rejected','refused')


def distance(a,b):
    """Vectorized Euclidean gap of oriented rectangles. Intersection gives zero."""
    best = np.inf
    separation = -np.inf
    for local, other in ((a,b),(b,a)):
        x,y,yaw,hx,hy = local
        u,v,angle,ax,ay = other
        c,s = np.cos(yaw),np.sin(yaw)
        dx,dy = (u-x)*c+(v-y)*s, (v-y)*c-(u-x)*s
        c,s = np.cos(angle-yaw),np.sin(angle-yaw)
        separation = np.maximum(separation, np.maximum(
            abs(dx)-hx-ax*abs(c)-ay*abs(s), abs(dy)-hy-ax*abs(s)-ay*abs(c)))
        for i,j in product((-1,1),repeat=2):
            q = np.maximum(abs(dx+i*ax*c-j*ay*s)-hx,0.)
            r = np.maximum(abs(dy+i*ax*s+j*ay*c)-hy,0.)
            best = np.minimum(best,q*q+r*r)
    return np.where(separation>0,np.sqrt(best),0.)


def geometry(path,poses):
    """The three campaign worlds have static box walls in the my_floor model."""
    world=ET.parse(path).find('world')
    corners=np.array(json.loads(FOOTPRINT))
    hx,hy=np.ptp(corners,axis=0)/2
    cars={}
    for i in CARS:
        link=world.find(f"model[@name='tb{i}']/link[@name='base_link']")
        offset=np.array(link.findtext('pose').split()[:2],float)+corners.mean(axis=0)
        x,y,a,_=poses[i].T
        dx,dy=offset
        cars[i]=(x+dx*np.cos(a)-dy*np.sin(a), y+dx*np.sin(a)+dy*np.cos(a), a,hx,hy)
    walls={}
    floor=world.find("model[@name='my_floor']")
    if floor.find('pose') is not None:
        raise ValueError('Expected the campaign floor frame at world origin')
    for link in floor.findall('link'):
        x,y,_,roll,pitch,yaw=map(float,link.findtext('pose').split())
        collision,=link.findall('collision')
        if roll or pitch or collision.find('pose') is not None:
            raise ValueError('Expected planar walls with centered collision geometry')
        w,h,_=map(float,collision.findtext('geometry/box/size').split())
        walls[link.get('name')]=(x,y,yaw,w/2,h/2)
    return cars,walls


def intervals(times, mask, minimum_ns):
    """Never bridge unobserved time over 100 ms, even in a stationary interval."""
    selected=np.flatnonzero(mask)
    cuts=np.flatnonzero((np.diff(selected)>1)|(np.diff(times[selected])>MAX_GAP))+1
    for chunk in np.split(selected,cuts):
        if len(chunk) and times[chunk[-1]]-times[chunk[0]]>=minimum_ns:
            yield int(chunk[0]),int(chunk[-1])


def stalls(times,pose,orders,i,j,mask):
    # Reset on actual motion, not jitter in low-speed wheel velocity.
    for first,last in intervals(times,mask,STALL):
        a=first
        for k in range(first+1,last+2):
            if k>last or any(orders[v][k]!=orders[v][a] or
                    math.dist(pose[v][k,:2],pose[v][a,:2])>=.04 or
                    abs(math.remainder(pose[v][k,2]-pose[v][a,2],2*math.pi))>=.25 for v in (i,j)):
                if times[k-1]-times[a]>=STALL:
                    yield dict(pair=[i,j],start_ns=int(times[a]),end_ns=int(times[k-1]),
                               seqs=[int(orders[i][a]),int(orders[j][a])])
                a=k


def measure(out):
    out=Path(out)
    read=lambda name:json.loads((out/name).read_text())
    required=('exit.json','order.json','trial.json','track.json','received.json',
              'scene.world','deliveries.jsonl','wifi/exit.json','wifi/summary.json')
    missing=[name for name in required if not (out/name).is_file()]
    if missing:
        return dict(available=False,missing=missing)
    trial,exits=read('trial.json'),read('exit.json')
    end=trial['end']
    ledger=[json.loads(line) for line in (out/'deliveries.jsonl').read_text().splitlines()]
    start=min((t for _,t,_,_,src,_,kind,_ in ledger if src==0 and kind=='rotate' and t<=end),default=None)
    if start is None or 'gazebo' not in exits:
        return dict(available=False,reason='missing task start or process closure')
    track=[(t,row) for t,row in read('track.json') if start<=t<=end]
    if not track:
        return dict(available=False,reason='no autonomous track')
    times=np.array([t for t,_ in track],dtype=np.int64)
    if (np.diff(times)<0).any():
        raise ValueError('Out-of-order simulation track')
    data=np.asarray([row for _,row in track])
    pose={i:data[:,i-1,:] for i in CARS}
    cars,walls=geometry(out/'scene.world',pose)
    events=[e for e in trial['events'] if start<=e[0]<=end]
    receipts=Counter((rx,dst,kind,seq) for _,_,_,rx,src,dst,kind,seq in ledger
                     if src==0 and start<=rx<=end)
    applied=Counter()
    actions={}
    targets={}
    retreats=set()
    waits=[]
    held={}
    cancels={}
    orders={i:np.zeros(len(times),dtype=int) for i in CARS}
    waiting={i:np.zeros(len(times),dtype=bool) for i in CARS}

    def release(i,t,reason):
        wait=held.pop(i)
        wait.update(end_ns=t,release=reason,duration_s=(t-wait['start_ns'])/NS)
        waiting[i][(times>=wait['start_ns'])&(times<t)]=True
        waits.append(wait)

    for t,i,kind,*arg in events:
        if kind=='goal' and arg[0]['type']=='goal':
            seq=arg[0]['seq']
            applied[t,i,kind,seq]+=1
            actions[i,seq]=dict(start_ns=t,end_ns=end,status='open')
        elif kind=='sent':
            targets[i,arg[0]]=arg[1:3]
        elif kind=='retreat':
            retreats.add((i,arg[0]))
        elif kind=='traffic':
            seq,cmd=arg
            applied[t,i,kind,seq]+=1
            if cmd in ('wait','cancel') and i not in held:
                held[i]=dict(robot=i,seq=seq,start_ns=t,command=cmd)
            if cmd=='go' and i in held and held[i]['seq']==seq:
                release(i,t,'go')
            if cmd=='cancel':
                cancels.setdefault((i,seq),t)
        elif kind in TERMINAL:
            seq=arg[0]
            if (i,seq) in actions:
                actions[i,seq].update(end_ns=t,status=kind)
            if i in held and held[i]['seq']==seq:
                release(i,t,kind)
    unresolved=sorted(held)
    for i in unresolved:
        release(i,end,'open')
    for (i,seq),a in actions.items():
        orders[i][(times>=a['start_ns'])&(times<a['end_ns'])]=seq

    recovery=[]
    for (i,seq),t in cancels.items():
        previous=actions[i,seq]
        confirmed=previous['status']=='canceled' and previous['end_ns']>=t
        item=dict(robot=i,seq=seq,command_ns=t,terminal=previous['status'],
                  confirmed=confirmed,reassigned=False,progress=None)
        if confirmed:
            item['canceled_ns']=previous['end_ns']
            for (k,n),a in actions.items():
                if k!=i or n<=seq or a['start_ns']<previous['end_ns']:
                    continue
                item.update(reassigned=True,next_seq=n,retreat=(k,n) in retreats,
                            next_ns=a['start_ns'],next_status=a['status'])
                idx=np.flatnonzero((times>=a['start_ns'])&(times<=a['end_ns']))
                if len(idx) and times[idx[0]]-a['start_ns']<=MAX_GAP:
                    dist=np.linalg.norm(pose[i][idx,:2]-targets[k,n],axis=1)
                    gain=float(dist[0]-dist.min())
                    item.update(gain_m=gain,progress=gain>=.10)
                break
        recovery.append(item)

    near=[]
    double=[]
    mutual=[]
    pair_min={}
    wall_min={}
    for i in CARS:
        best=math.inf
        for name,wall in walls.items():
            d=distance(cars[i],wall)
            at=int(d.argmin())
            if d[at]<best:
                best=float(d[at])
                wall_min[i]=dict(wall=name,gap_m=best,ns=int(times[at]))
    for i,j in combinations(CARS,2):
        gap=distance(cars[i],cars[j])
        at=int(gap.argmin())
        pair_min[f'{i}-{j}']=dict(gap_m=float(gap[at]),ns=int(times[at]))
        center=np.linalg.norm(pose[i][:,:2]-pose[j][:,:2],axis=1)
        moving_i,moving_j=pose[i][:,3]>=SPEED,pose[j][:,3]>=SPEED
        for a,b in intervals(times,(center<=NEAR)&(moving_i|moving_j),100_000_000):
            both=moving_i[a:b+1]&moving_j[a:b+1]
            # Merely leaving closely spaced starts does not establish an encounter.
            segments=[]
            for u,v in intervals(times[a:b+1],both,100_000_000):
                u,v=a+u,a+v
                k=u+int(center[u:v+1].argmin())
                segments.append(dict(start_ns=int(times[u]),end_ns=int(times[v]),
                    min_gap_m=float(gap[u:v+1].min()),closest_center_ns=int(times[k]),
                    closing_m=float(center[u:k+1].max()-center[k]),
                    reopening_m=float(center[k:v+1].max()-center[k])))
            near.append(dict(pair=[i,j],start_ns=int(times[a]),end_ns=int(times[b]),
                             min_gap_m=float(gap[a:b+1].min()),both_moving=segments,
                             approaching=any(s['closing_m']>=.04 for s in segments),
                             reopened=any(min(s['closing_m'],s['reopening_m'])>=.04 for s in segments)))
        relevant=(orders[i]>0)&(orders[j]>0)&(center<=REACH)
        double.extend(stalls(times,pose,orders,i,j,relevant))
        mutual.extend(stalls(times,pose,orders,i,j,relevant&waiting[i]&waiting[j]))

    last=read('received.json')['states']
    wifi=read('wifi/summary.json')
    unmatched=sum((applied-receipts).values())
    summary=dict(available=True,reason=trial['reason'],process_ok=not any(exits.values()),
        ledger_ok=bool(read('wifi/exit.json')['clean'] and wifi['frames_in']==wifi['frames_out']==len(ledger)
                       and unmatched==0),unmatched_actions=unmatched,
        start_ns=start,end_ns=end,samples=len(times),
        max_sample_gap_ms=float(np.diff(np.r_[start,times,end]).max()/1e6),
        min_gap_m=min(r['gap_m'] for r in pair_min.values()),
        min_wall_gap_m=min(r['gap_m'] for r in wall_min.values()),
        near_episodes=len(near),moving_near_episodes=sum(bool(r['both_moving']) for r in near),
        moving_encounters=sum(r['approaching'] for r in near),
        approached_then_separated=sum(r['reopened'] for r in near),
        mutual_waits=len(mutual),stall_pairs=len(double),waits=sum(r['command']=='wait' for r in waits),
        resumed=sum(w['release']=='go' for w in waits),
        traffic_cancels=len(cancels),confirmed_cancels=sum(r['confirmed'] for r in recovery),
        reassigned=sum(r['reassigned'] for r in recovery),recovered=sum(r['progress'] is True for r in recovery),
        end_waiting=unresolved,
        last_report_waiting=[int(i) for i,s in last.items() if s.get('waiting')],
        last_report_blocked=[int(i) for i,s in last.items() if s.get('blocked')],
        pending_at_end=[i for (i,n),a in actions.items() if a['status']=='open'])
    report=dict(**summary,thresholds=dict(near_centers_m=NEAR,moving_mps=SPEED,
        moving_duration_s=.10,closing_m=.04,max_gap_s=MAX_GAP/NS,stall_s=STALL/NS,stall_center_limit_m=REACH,
        stall_translation_m=.04,stall_rotation_rad=.25,progress_m=.10),
        near=near,pair_stalls=double,mutual_wait_candidates=mutual,wait_intervals=waits,
        recovery=recovery,pair_min=pair_min,wall_min=wall_min,
        traffic_receipts=sum(v for (_,_,k,_),v in receipts.items() if k=='traffic'),
        traffic_applied=sum(v for (_,_,k,_),v in applied.items() if k=='traffic'))
    (out/'traffic.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return summary


if __name__=='__main__':
    for name in sys.argv[1:]:
        print(name,json.dumps(measure(name),allow_nan=False))
