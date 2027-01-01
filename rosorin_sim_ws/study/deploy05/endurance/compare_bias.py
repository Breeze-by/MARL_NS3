"""Compare the two live EKFs on their common clock, offline against Gazebo."""
import csv,json,sys
from pathlib import Path
import numpy as np

out=Path(sys.argv[1])
rows=list(csv.DictReader((out/'trace.csv').open()))
def field(name):
    return np.array([float(r[name]) for r in rows])
origin=field('sim_ns')
xy=np.array([field('x'),field('y')]).T
truth_yaw=np.unwrap(field('yaw'))
def metrics(d):
    return dict(median=float(np.median(d)),p95=float(np.percentile(d,95)),maximum=float(d.max()),last=float(d[-1]))
def compare(topic):
    t,index=np.unique(field(topic+'_ns'),return_index=True)
    return t,np.stack([field(topic+'_'+k)[index] for k in ('x','y','yaw')],axis=1)
d={k:compare(k) for k in ('raw','ekf','off')}
times=origin[(origin>=max(t[0] for t,_ in d.values()))&(origin<=min(t[-1] for t,_ in d.values()))]
def interp(t,x):
    return np.interp(times,t,x)
p=np.stack([interp(origin,q) for q in xy.T],axis=1)
yaw=interp(origin,truth_yaw)
result=dict(samples=len(times),seconds=(times[-1]-times[0])/1e9)
series={}
for key,(t,pose) in d.items():
    est=np.stack([interp(t,q) for q in pose[:,:2].T],axis=1)
    err=interp(t,np.unwrap(pose[:,2]))-yaw
    distances=np.linalg.norm(est-p,axis=1)
    angles=np.degrees(abs(np.arctan2(np.sin(err),np.cos(err))))
    series[key+'_m']=distances
    series[key+'_deg']=angles
    result[key]=dict(position_m=metrics(distances),yaw_deg=metrics(angles),max_span_ms=np.diff(t).max()/1e6)
gyro={k:{} for k in ('imu','imu_off','imu_corrected')}
for r in csv.DictReader((out/'imu.csv').open()):
    stamp=int(r['sim_ns'])
    if times[0]<=stamp<=times[-1]:
        gyro[r['topic']][stamp]=float(r['wz'])
coincident=sorted(set(gyro['imu'])&set(gyro['imu_off'])&set(gyro['imu_corrected']))
result['counts']={k:len(a) for k,a in gyro.items()}
result['common_stamps']=len(coincident)
result['max_wz_change_rad_s']={k:max(abs(gyro[k][t]-gyro['imu_corrected'][t]) for t in coincident) for k in ('imu','imu_off')}
with (out/'errors.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['t',*series])
    w.writerows(zip((times-times[0])/1e9,*series.values()))
text=json.dumps(result,indent=2,allow_nan=False)
print(text)
(out/'bias-summary.json').write_text(text+'\n')
