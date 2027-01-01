"""Read the SLAM projection trace and check offline timing/equivalence evidence."""
from pathlib import Path
import csv
import json
import re
import sys
import numpy as np

folder=Path(sys.argv[1])
mode=sys.argv[2] if len(sys.argv)>2 else 'normal'
log=(folder/'nav.log').read_text()
rows=[{k:int(v) for k,v in re.findall(r'(\w+)=(\d+)',line)}
      for line in log.splitlines() if 'ROSOrinSnapshot06 scans=' in line]
if not rows or not all(r['check']==int(mode=='verify') for r in rows):
    raise RuntimeError('Missing or incorrect SLAM bundle')
if 'do_bias_estimation=False' not in log:
    raise RuntimeError('Gyro mode differs from loop06')
with (folder/'projection.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
def metrics(values):
    return dict(max=float(np.max(values)),p95=float(np.percentile(values,95)),median=float(np.median(values)))
report=dict(projections=len(rows),scans=rows[-1]['scans'],checked=sum(r['check'] for r in rows),
            integrated_after_observation=sum(r['integrated']>r['observation'] for r in rows),
            nonmonotonic_observation=sum(b['observation']<a['observation'] for a,b in zip(rows,rows[1:])),
            timings_ms={key[:-3]:metrics([r[key]*.001 for r in rows]) for key in rows[0] if key.endswith('_us')})
events=[json.loads(x) for x in (folder/'events.jsonl').read_text().splitlines()]
exit_codes=json.loads((folder/'exit.json').read_text())
report.update(exit_codes=exit_codes,final=events[-1],tolerance=events[0]['tolerances'])
result=json.dumps(report,indent=2)
(folder/'projection.json').write_text(result+'\n')
print(result)
if (report['integrated_after_observation'] or report['nonmonotonic_observation'] or
    any(exit_codes.values()) or events[-1].get('reason')!='duration' or
    not events[-1]['drive'][-1] or events[0]['tolerances']!=[.10,.10]):
    raise SystemExit(1)
