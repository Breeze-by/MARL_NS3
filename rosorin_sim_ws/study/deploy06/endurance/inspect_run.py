"""Read a completed checkpoint of the deployment endurance trial, without altering the record."""
from pathlib import Path
import csv,json,re,sys
import numpy as np

p=Path(sys.argv[1])
until=int(sys.argv[2]) if len(sys.argv)>2 else None
trace=list(csv.DictReader((p/'trace.csv').open()))
begin=int(trace[0]['sim_ns'])
if until and float(trace[-1]['elapsed_s'])<until:
    raise SystemExit('Requested checkpoint has not elapsed')
end=begin+int(until*1e9) if until else int(trace[-1]['sim_ns'])
log=(p/'nav.log').read_text()
maps=[{k:int(v) for k,v in re.findall(r'(\w+)=(\d+)',line)} for line in log.splitlines()
      if 'ROSOrinSnapshot06 scans=' in line and 'scan_work_us=' in line]
# A Karto node index has no ROS stamp. Attribute it to the first snapshot
# containing that node, rather than inventing a sub-second processing time.
nodes=[tuple(map(int,v)) for v in re.findall(
    r'ROSOrinKarto06b (?:smear=1 )?node=(\d+) links_us=(\d+) loop_us=(\d+)',log)]
corrections=[tuple(map(int,v)) for v in re.findall(
    r'ROSOrinCorrections06b nodes=(\d+) solve_us=(\d+) update_us=(\d+)',log)]
prior=max((m['scans'] for m in maps if m['observation']<begin),default=0)
by_interval=[]
for i in range(begin,end,300*10**9):
    j=min(i+300*10**9,end)
    rows=[r for r in maps if i<=r['observation']<j]
    if not rows:
        continue
    stats={'start_s':(i-begin)/1e9,'end_s':(j-begin)/1e9,'maps':len(rows),'scans':rows[-1]['scans']}
    for key in ['capture','raster','scan_wait','scan_work','commit']:
        values=np.asarray([row[key+'_us'] for row in rows])*.001
        stats[key+'_p95_ms']=round(float(np.percentile(values,95)),3)
        stats[key+'_max_ms']=round(float(values.max()),3)
    if nodes:
        stop=stats['scans']
        for tag,keys,group in (
                ('nodes',('links','loop'),[n for n in nodes if prior<=n[0]<stop]),
                ('corrections',('solve','update'),[c for c in corrections if prior<c[0]<=stop])):
            stats[tag]=len(group)
            for col,key in enumerate(keys,1):
                values=np.asarray([v[col] for v in group])*.001
                stats[key+'_p95_ms']=round(float(np.percentile(values,95)),3) if group else None
                stats[key+'_max_ms']=round(float(values.max()),3) if group else None
        prior=stop
    by_interval.append(stats)
    print(stats)
if until or (p/'exit.json').exists():
    filename='timings'+(f'_{until}' if until else '')+'.csv'
    with (p/filename).open('w') as f:
        w=csv.DictWriter(f,fieldnames=by_interval[0])
        w.writeheader()
        w.writerows(by_interval)
