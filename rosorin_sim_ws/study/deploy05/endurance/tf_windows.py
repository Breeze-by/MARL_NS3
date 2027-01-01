"""Offline coincidence check of aged TF observations and map deliveries."""
import csv,sys
from pathlib import Path
import numpy as np

for name in sys.argv[1:]:
    folder=Path(name)
    data=list(csv.DictReader((folder/'trace.csv').open()))
    t=np.array([int(r['sim_ns']) for r in data])
    age=t-np.array([int(r['tf_ns']) for r in data])
    maps=t[np.diff([int(r['map_count']) for r in data],prepend=0)>0]
    hits=np.flatnonzero(age>=200_000_000)
    rows=[]
    for run in np.split(hits,np.flatnonzero(np.diff(hits)>1)+1):
        if not len(run):
            continue
        peak=run[np.argmax(age[run])]
        closest=maps[np.abs(maps-t[peak]).argmin()]
        rows.append([t[run[0]],t[run[-1]],t[peak],age[peak]/1e6,closest,(closest-t[peak])/1e6])
    with (folder/'tf_windows.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['first_ns','last_ns','peak_ns','max_tf_age_ms','nearest_map_receipt_ns','map_minus_peak_ms'])
        w.writerows(rows)
    print(name,len(rows),sum(abs(r[-1])<=100 for r in rows))
