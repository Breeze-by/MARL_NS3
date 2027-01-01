"""Offline assertions for deployment-only fleet trials. Never feeds the controller."""
import csv
import json
import math
from pathlib import Path
from itertools import combinations
import sys
from nav.meeting import gap


def channel_proof(out, affected):
    # Confirm both the source intervention and the actual radio channel samples.
    events, links = [], set()
    with (out/'wifi/trace.csv').open() as stream:
        for row in csv.DictReader(stream):
            t=int(row['g_ns'])
            if row['event']=='BurstLossDb':
                events.append((t,float(row['detail'])))
            if row['event']!='Channel' or not 25_500_000_000<=t<26_300_000_000:
                continue
            meta=dict(item.split('=',1) for item in row['detail'].split(';'))
            a,b=int(row['node']),int(meta['dst'])
            if min(a,b)!=0 or max(a,b) not in (1,2,3):
                continue
            db=160 if max(a,b) in affected else 0
            expected=16-46.78453768787386-20*math.log10(float(meta['distance_m']))-db
            if abs(float(row['power_dbm'])-expected)>.01:
                return False
            links.add((a,b))
    return events==[(25_500_000_000,160.),(26_300_000_000,0.)] and len(links)==6


def score(out):
    def read(name):
        return json.loads((out/name).read_text())
    result=read('trial.json')
    track=read('track.json')
    mode=result['mode']
    wifi=read('wifi/summary.json')
    ledger=[json.loads(line) for line in (out/'deliveries.jsonl').read_text().splitlines()]
    codes=read('exit.json')
    checks=dict(processes=set(codes)=={'gazebo','tb1','tb2','tb3'} and not any(codes.values())
                and all('process has died' not in (out/(k+'.log')).read_text() for k in codes),
                radio=read('wifi/exit.json')['clean']
                and wifi['frames_in']==wifi['frames_out']==len(ledger),
                contacts=all(c['frames']>0 and not c['contacts'] for c in result['cars'].values()),
                stop=all(c['drive'] and c['drive'][14] and max(map(abs,c['drive'][5:13]))<.01
                         and c['status'] not in ('active','pending') for c in result['cars'].values()))
    def link_pose(r):
        x,y,a,_=r
        return x-.00519*math.cos(a)-.000028*math.sin(a),y-.00519*math.sin(a)+.000028*math.cos(a),a
    minimum=min(gap(link_pose(p),link_pose(q)) for _,states in track for p,q in combinations(states,2))
    checks['gap']=minimum>0
    details=dict(min_gap_m=minimum)
    affected={2} if mode=='isolate' else {1,2,3}
    for i in range(1,4):
        car=result['cars'][str(i)]
        received=[r for r in ledger if r[5]==i and r[6]=='heartbeat']
        checks[f'radio{i}']=bool(received and any(r[4]==i and r[6]=='map' for r in ledger)
                                   and any(r[4]==i and r[6]=='state' for r in ledger))
        if mode in ('burst','isolate'):
            peak=max((p[i-1][3] for t,p in track if 24e9<=t<=25.5e9),default=0)
            stopped=[p[i-1] for t,p in track if 28e9<=t<=30e9]
            if not stopped:
                checks[f'outage{i}']=False
                continue
            drift=max(math.dist(r[:2],stopped[0][:2]) for r in stopped)
            details[str(i)]=dict(peak_mps=peak,post_recovery_displacement_m=drift)
            if i not in affected:
                checks[f'connected{i}']=not car['fault'] and peak>.12 and drift>.20
                continue
            checks[f'outage{i}']=(peak>.12 and car['fault']=='heartbeat' and
                25.5e9<car['when']<26.3e9 and any(r[1]>26.3e9 and r[3]<28e9 for r in received)
                and drift<.003 and car['seq']>0)
        else:
            checks[f'healthy{i}']=not car['fault']
    if mode in ('burst','isolate'):
        checks['burst']=(result['reason']=='outage_complete' and wifi['mode']=='burst'
                         and channel_proof(out,affected))
    elif mode=='passage':
        crossings=[]
        for i in range(3):
            path=[p[i][0] for _,p in track]
            crossings.append((min(path)<-.5 and max(path)>.5))
        checks['passage']=result['reason']=='passage_complete' and all(crossings)
        checks['exclusive']=all(sum(abs(q[0])<.45 for q in poses)<=1 for _,poses in track)
    else:
        checks['finished']=result['reason']=='frontiers_exhausted' and any(
            e[2]=='succeeded' and e[3]>3 for e in result['events'])
    report=dict(passed=all(checks.values()),checks=checks,**details)
    (out/'audit.json').write_text(json.dumps(report,indent=2))
    if mode=='explore':
        from nav.fleet_map_score import score as map_score
        assessment=map_score(out)
        (out/'map_score.json').write_text(json.dumps(assessment,indent=2,allow_nan=False))
        print('Offline map quality',assessment['quality_valid_coverage'])
        if not assessment['passed']:
            raise SystemExit(1)
    print(report,flush=True)
    if not report['passed']:
        raise SystemExit(1)


if __name__=='__main__':
    score(Path(sys.argv[1]))
