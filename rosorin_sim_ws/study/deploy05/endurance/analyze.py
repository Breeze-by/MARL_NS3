"""Score the independent observer after an endurance run or at a completed checkpoint."""
import csv,json,math,re,sys
from collections import Counter
from pathlib import Path

import numpy as np

def analyze(folder,limit):
    raw=list(csv.DictReader((folder/'trace.csv').open()))
    by_time={int(r['sim_ns']):r for r in raw}
    samples=list(by_time.values())
    events=[json.loads(s) for s in (folder/'events.jsonl').read_text().splitlines()]
    times=np.asarray([float(r['elapsed_s']) for r in samples])
    stops={}
    for v in events:
        if v['event']=='terminal':
            stops[v['goal']]=v
    if limit:
        if times[-1]<limit:
            raise ValueError(f'Only {times[-1]} simulation seconds recorded')
        end=times.searchsorted(limit)
    else:
        end=len(times)-1
    end=int(end)
    times=times[:end+1]
    samples=samples[:end+1]
    elapsed=float(times[-1])
    def field(key):
        return np.asarray([float(r[key]) for r in samples])
    ns=field('sim_ns')
    x,y,angle=field('x'),field('y'),field('yaw')
    v=field('speed')
    def metrics(data):
        return dict(last=data[-1],median=float(np.median(data)),p95=float(np.percentile(data,95)),maximum=float(data.max()))
    def yaw(data):
        return np.abs(np.arctan2(np.sin(data),np.cos(data)))
    errors={}
    for family in ['raw','ekf','slam']:
        values=np.hypot(field(family+'_x')-x,field(family+'_y')-y)
        angles=np.degrees(yaw(field(family+'_yaw')-angle))
        errors[family]=dict(position_m=metrics(values),heading_deg=metrics(angles))
    ages={}
    for key in ['raw_ns','ekf_ns','tf_ns','scan_ns','corrected_ns','map_ns']:
        if key in samples[0]:
            ages[key.replace('_ns','_ms')]=metrics((ns-field(key))*1e-6)
    positions=[]
    for event in events:
        if event['event']!='settle_sample' or event['elapsed_s']>elapsed:continue
        k=event['goal']
        e=stops[k]
        j=times.searchsorted(event['elapsed_s'])
        # Use only data after action completion; require 0.10 s of consecutive
        # rest in the last 0.20 s before dispatching another goal.
        left=times.searchsorted(max(e['elapsed_s'],times[j]-.20))
        span=slice(left,j+1);dt=np.diff(times[span])
        still=bool(len(dt) and times[j]-times[left]>=.10 and dt.max()<=.060001 and
                   v[span].max()<=.015 and (yaw(np.diff(angle[span]))/dt).max()<=.10 and
                   max(abs(a) for a in event['drive'][5:13])<.01)
        tx,ty,target_yaw=event['target']
        xyerr=math.hypot(x[j]-tx,y[j]-ty)
        positions.append(dict(goal=k,lap=(k-1)//6+1,waypoint=(k-1)%6+1,status=e['status'],
                              settled=still,t_s=times[j],x_m=x[j],y_m=y[j],truth_error_m=xyerr,
                              yaw_error_deg=math.degrees(math.remainder(angle[j]-target_yaw,2*math.pi)),
                              estimated_error_m=math.hypot(float(samples[j]['slam_x'])-tx,float(samples[j]['slam_y'])-ty),
                              within_10cm=bool(still and e['status']==4 and xyerr<=.10)))
    successful=[p for p in positions if p['status']==4]
    settled=[p for p in successful if p['settled']]
    return_errors=[p['truth_error_m'] for p in settled if p['waypoint']==6]
    full=sum(n==6 for n in Counter(p['lap'] for p in settled).values())
    memory=field('slam_rss_kib')/1024
    stats=dict(checkpoint_sim_s=elapsed,host_s=field('host_s')[-1],real_time_factor=elapsed/field('host_s')[-1],
        samples=len(times),max_observer_gap_s=float(np.diff(times).max()),
        duration_moving_s=float(np.diff(times)[v[:-1]>.015].sum()),sampled_distance_m=float(np.hypot(np.diff(x),np.diff(y)).sum()),
        sent=sum(e['event']=='sent' and e['elapsed_s']<=elapsed for e in events),
        map_rejected=sum(e['event']=='unavailable' and e['elapsed_s']<=elapsed for e in events),
        terminal_status=Counter(str(e['status']) for e in stops.values() if e['elapsed_s']<=elapsed),
        settled_samples=len(positions),succeeded=len(successful),settled=len(settled),within_10cm=sum(p['within_10cm'] for p in settled),
        complete_laps=full,return_errors_m=return_errors,maximum_arrival_m=max((p['truth_error_m'] for p in settled),default=None),
        errors=errors,ages=ages,slam_rss_mib=dict(start=memory[0],**metrics(memory)),
        map_frames=int(field('map_count')[-1]-field('map_count')[0]),width=int(field('width')[-1]),height=int(field('height')[-1]),
        contacts=int(field('contacts')[-1]),blocked_samples=sum(r['blocked']=='True' for r in samples))
    gaps=np.diff(times)
    stats.update(observer_gaps_over_100ms=int((gaps>.100001).sum()),
                 largest_gap_after_s=float(times[gaps.argmax()]))
    if 'tf_ns' in samples[0]:
        tflag=ns-field('tf_ns')>=300e6
        stats['tf_observer_ge_300ms']=int(tflag.sum())
        stats['tf_observer_ge_300ms_after_gap']=int((tflag[1:]&(gaps>.100001)).sum())
    if not limit:
        if events[-1]['event']=='end':
            stats.update(end=events[-1])
        stats['exit_codes']=json.loads((folder/'exit.json').read_text())
        log=(folder/'nav.log').read_text()
        timing=[tuple(map(int,x)) for x in re.findall(r'Nav2 timing cycles=(\d+) missed=(\d+) host_late=(\d+) max_gap_ns=(\d+) max_work_us=(\d+)',log)]
        stats.update(control_cycles=sum(t[0] for t in timing),missed=sum(t[1] for t in timing),
                     host_late=sum(t[2] for t in timing),max_control_gap_ms=max((t[3]/1e6 for t in timing),default=None))
    name=f'checkpoint_{limit}' if limit else 'summary'
    if positions:
        with (folder/(name+'-arrivals.csv')).open('w') as f:
            w=csv.DictWriter(f,fieldnames=positions[0].keys());w.writeheader();w.writerows(positions)
    text=json.dumps(stats,indent=2,allow_nan=False)
    (folder/(name+'.json')).write_text(text+'\n')
    print(text)

if __name__=='__main__':
    analyze(Path(sys.argv[1]),int(sys.argv[2]) if len(sys.argv)>2 else None)
