"""Compare unwrapped body yaw to raw angular velocity, fused IMU, EKF and SLAM."""
from pathlib import Path
import csv,json,sys
import numpy as np

folder=Path(sys.argv[1])
rows=list(csv.DictReader((folder/'trace.csv').open()))
messages={'imu_corrected':[],'imu':[]}
for item in csv.DictReader((folder/'imu.csv').open()):
    messages[item['topic']].append(item)

def col(rows,key):
    return np.array([float(r[key]) for r in rows])
sim=col(rows,'sim_ns')/1e9
t=sim-sim[0]
vectors={k:np.unwrap(col(rows,k)) for k in ('yaw','raw_yaw','ekf_yaw','slam_yaw')}
stats={}
for sensor,records in messages.items():
    stamps=col(records,'sim_ns')/1e9
    wz=col(records,'wz')
    diff=np.diff(stamps)
    values=np.r_[0.,np.cumsum((wz[1:]+wz[:-1])*.5*diff)]
    vectors[sensor+'_integral']=np.interp(sim,stamps,values)
    stats[sensor]=dict(count=len(stamps),max_dt_s=float(diff.max()),gaps_above_40ms=int((diff>.0401).sum()))
    if sensor=='imu':
        vectors['imu_yaw']=np.interp(sim,stamps,np.unwrap(col(records,'yaw')))
relative={k:np.degrees(v-v[0]) for k,v in vectors.items()}
indices=np.unique(np.r_[np.searchsorted(t,np.arange(0,t[-1],30)),len(t)-1])
with (folder/'angular.csv').open('w') as out:
    writer=csv.writer(out)
    writer.writerow(['elapsed_s',*relative])
    for i in indices:
        writer.writerow([t[i],*(v[i] for v in relative.values())])
stats['duration_s']=float(t[-1])
stats['net_degrees']={k:float(v[-1]) for k,v in relative.items()}
stats['degrees_relative_to_body']={k:float(v[-1]-relative['yaw'][-1]) for k,v in relative.items()}
text=json.dumps(stats,indent=2)
(folder/'angular.json').write_text(text+'\n')
print(text)
