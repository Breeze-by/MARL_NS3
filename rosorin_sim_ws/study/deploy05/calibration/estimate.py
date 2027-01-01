"""Read only raw LaserScan rows and the wall orientations of an aligned square.
python3 -B -m study.deploy05.calibration.estimate study/deploy05/calibration/static.*/raw.csv
"""
import csv
import json
from pathlib import Path
import sys

import numpy as np


def fit(scan, first, step):
    # Wall normals in the jig are 0, pi, pi/2, -pi/2 in the robot frame.
    # In local wall coordinates u*cos(yaw)-v*sin(yaw) is constant. Fit the
    # tangent by orthogonal regression. Exclude corner rays using a fixed
    # +/-30 degree window and estimate wall distance as a free intercept.
    angles=first+np.arange(len(scan))*step
    values=[]
    for normal in (0.,np.pi,np.pi/2,-np.pi/2):
        a=angles-normal
        keep=(np.cos(a)>=np.cos(np.pi/6)) & np.isfinite(scan) & (scan>0)
        d=scan[keep]
        if len(d)<50:
            raise ValueError('Insufficient straight-wall returns')
        u,v=d*np.cos(a[keep]),d*np.sin(a[keep])
        _,_,directions=np.linalg.svd(np.column_stack([u-u.mean(),v-v.mean()]),full_matrices=False)
        tangent=directions[0]
        yaw=np.arctan(tangent[0]/tangent[1])
        values.append([yaw,np.std(u*np.cos(yaw)-v*np.sin(yaw)),len(d)])
    return np.asarray(values)


def estimate(path):
    cars={k:[] for k in ('tb1','tb2','tb3')}
    with path.open() as f:
        reader=csv.reader(f)
        next(reader)
        for car,t,first,step,*r in reader:
            cars[car].append((int(t),fit(np.asarray(r,dtype=float),float(first),float(step))))
    summary={}
    offsets={}
    for car,rows in cars.items():
        stamps,fits=zip(*rows)
        if len(rows)!=30 or not np.all(np.diff(stamps)==100_000_000):
            raise ValueError(f'{car}: incomplete 10 Hz capture')
        results=np.array(fits)
        front_back=results[:,:2,0].mean(axis=1)
        held_out=results[:,2:,0].mean(axis=1)
        yaw=float(front_back.mean())
        offsets[car]=yaw
        summary[car]=dict(scans=len(rows),first_ns=stamps[0],last_ns=stamps[-1],
            yaw_rad=yaw,yaw_deg=float(np.degrees(yaw)),
            scan_sd_deg=float(np.std(np.degrees(front_back),ddof=1)),
            first_half_deg=float(np.degrees(front_back[:15].mean())),
            second_half_deg=float(np.degrees(front_back[15:].mean())),
            heldout_left_right_deg=float(np.degrees(held_out.mean())),
            heldout_residual_deg=float(np.degrees(held_out.mean()-yaw)),
            fit_samples=int(results[:,:2,2].sum()),validation_samples=int(results[:,2:,2].sum()),
            wall_rms_mm=float(1000*np.sqrt(np.mean(results[:,:,1]**2))))
    (path.parent/'lidar-yaw.json').write_text(json.dumps(offsets,indent=2)+'\n')
    (path.parent/'quality.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


if __name__=='__main__':
    print(json.dumps(estimate(Path(sys.argv[1])),indent=2))
