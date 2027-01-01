"""A prescribed sliding panel and its independent offline encounter evidence."""
import json
from pathlib import Path
from xml.etree import ElementTree as ET

# (x, y, dx, dy) in the map's Gazebo world. All three swept boxes are
# contained in free corridors of the named fixture. No online robot state.
PATHS = {'x': (-.55,-2.03,0.,.96), 'z': (4.8,-3.25,2.,0.), 'w': (-4.3,-2.72,1.85,0.)}


def install(world, out, args):
    from nav.room import box
    x,y,dx,dy = PATHS[args.map]
    one_way = args.profile in ('crossing','combo')
    if one_way and args.map=='w':
        y=-2.55
    library = 'libone_way_panel.so' if one_way else 'libmoving_panel.so'
    width,height = (.12,.22) if dy else (.22,.12)
    panel = ET.fromstring(box('sliding_panel',f'{x} {y} .40',f'{width} {height} .80'))
    plugin = ET.SubElement(panel,'plugin',name='moving_panel',
        filename='/media/study/deploy05/dynamic_build/build/'+library)
    path = dict(dx=dx,dy=dy,period_s=6.,begin_s=22.)
    for name,v in dict(**path,directory=str(out.resolve())).items():
        ET.SubElement(plugin,name).text = str(v)
    world.append(panel)
    return dict(name='sliding_panel',x=x,y=y,width=width,depth=height,height=.8,
                library=library,one_way=one_way,
                motion='cosine half-cycle then hold' if one_way else 'cosine traversal, fixed timeline',**path)


def hits(out, i, poses, stamps, panel, spec):
    """Match timed raw rays against the moving box. No use in navigation."""
    import numpy as np
    import re
    from nav.deskew import LASER, SECTOR
    scans=np.loadtxt(out/f'panel-tb{i}.csv',delimiter=',',dtype=np.int64,ndmin=2)
    scans=scans[(scans[:,0]>=stamps[0]) & (scans[:,0]+90_000_000<=stamps[-1])]
    if not len(scans):
        return dict(scans=0,available=False)
    t=scans[:,0,None]+np.arange(10)*10_000_000
    right=np.searchsorted(stamps,t).clip(1,len(stamps)-1)
    aligned=(stamps[right]-stamps[right-1]<=60_000_000)
    at=np.searchsorted(panel[:,0],t).clip(1,len(panel)-1)
    aligned &= panel[at,0]==t
    velocity=np.hypot(*(panel[at,1:]-panel[at-1,1:]).transpose(2,0,1))*100
    x,y,yaw,speed=poses.T
    heading=np.interp(t,stamps,np.unwrap(yaw))
    origin=np.interp(t,stamps,x)+1j*np.interp(t,stamps,y)+LASER*np.exp(1j*heading)
    dx=panel[at,1]-origin.real
    dy=panel[at,2]-origin.imag
    angle=np.arange(450)*(2*np.pi/450)
    sensor=json.loads((out/'perturb.json').read_text()).get('cars',{}).get(f'tb{i}',{})
    # The offline ray-box audit must use the perturbed physical yaw. Control
    # still uses its nominal mounting transform.
    phi=heading[:,SECTOR]+angle+np.deg2rad(sensor.get('lidar_yaw_offset_deg',0.))
    # Slab intersection, using the first positive range of the real face.
    with np.errstate(divide='ignore',invalid='ignore'):
        tx1=(dx[:,SECTOR]-spec['width']/2)/np.cos(phi)
        tx2=(dx[:,SECTOR]+spec['width']/2)/np.cos(phi)
        ty1=(dy[:,SECTOR]-spec['depth']/2)/np.sin(phi)
        ty2=(dy[:,SECTOR]+spec['depth']/2)/np.sin(phi)
    entry=np.maximum(np.minimum(tx1,tx2),np.minimum(ty1,ty2))
    leave=np.minimum(np.maximum(tx1,tx2),np.maximum(ty1,ty2))
    d=scans[:,1:]/1000.
    matches=(aligned[:,SECTOR] & (entry>0) & (leave>=entry) & (d>0) & (np.abs(d-entry)<=.03))
    moving=matches & (velocity[:,SECTOR]>.05)
    facing=moving & (d<=.50) & (np.abs(d*np.sin(angle))<=.18) & (np.cos(angle)>0)
    near=(moving & (d<=1.)).sum(axis=1)>=3
    front=facing.sum(axis=1)>=3
    interacting=(facing & (np.interp(t,stamps,speed)[:,SECTOR]>=.05)).sum(axis=1)>=3
    # A successful early hold can prevent a close approach altogether. Keep
    # the original close-range test and report the earlier evidence separately.
    holds=[]
    log=out/f'gate{i}.log'
    rays=(moving & (d<=1.75)).sum(axis=1)
    for match in re.finditer(r'Moving hold sim_ns=(\d+) distance_m=([\d.]+) speed_mps=([\d.]+)',
                             log.read_text() if log.exists() else ''):
        stamp=int(match[1])
        if not stamps[0]<=stamp<=stamps[-1]:
            continue
        visible=(scans[:,0]<=stamp-90_000_000)&(scans[:,0]>=stamp-200_000_000)&(rays>=3)
        after=speed[(stamps>=stamp)&(stamps<stamp+1_000_000_000)]
        before=speed[(stamps<=stamp)&(stamps>stamp-200_000_000)]
        holds.append(dict(sim_ns=stamp,distance_m=float(match[2]),predicted_speed_mps=float(match[3]),
                          prior_panel_returns=int(rays[visible].sum()),
                          prior_peak_mps=float(before.max()) if len(before) else None,
                          next_min_mps=float(after.min()) if len(after) else None))
    first=None
    if interacting.any():
        idx=np.flatnonzero(interacting)[0]
        ray=np.flatnonzero(facing[idx])[0]
        event=int(t[idx,SECTOR[ray]])
        window=speed[(stamps>=event)&(stamps<event+1_000_000_000)]
        first=dict(ray_ns=event, closest_panel_range_m=float(d[idx,facing[idx]].min()),
                   before_mps=float(np.interp(event,stamps,speed)),
                   min_next_second_mps=float(window.min()) if len(window) else None)
    return dict(available=True,scans=len(scans),complete_pose_scans=int(aligned.all(axis=1).sum()),
                moving_panel_matches=int(moving.sum()), near_scans=int(near.sum()),
                front_scans=int(front.sum()), moving_front_scans=int(interacting.sum()), first=first,
                hold_count=len(holds),holds_with_panel=sum(h['prior_panel_returns']>0 for h in holds),
                holds=holds)


def measure(out):
    """After shutdown, use independent poses, panel log and raw scan records."""
    import numpy as np
    from nav.campaign_traffic import geometry, distance
    out=Path(out)
    spec=json.loads((out/'perturb.json').read_text())['obstacle']
    trial=json.loads((out/'trial.json').read_text())
    start,end=trial['start'],trial['end']
    track=dict(json.loads((out/'physical.json').read_text()))
    panel=np.loadtxt(out/'panel.csv',delimiter=',',skiprows=1)
    stamps=np.array(sorted(t for t in track if start<=t<=end and panel[0,0]<=t<=panel[-1,0]))
    poses=np.array([track[t] for t in stamps])
    cars,_=geometry(out/'scene.world',{i:poses[:,i-1,:] for i in (1,2,3)})
    obstacle=(np.interp(stamps,panel[:,0],panel[:,1]),np.interp(stamps,panel[:,0],panel[:,2]),
              0.,spec['width']/2,spec['depth']/2)
    result=dict(start_ns=start,end_ns=end,trace_samples=len(stamps),
                max_pose_gap_ms=float(np.diff(stamps).max()/1e6),
                panel_excursion_m=float(np.hypot(np.ptp(obstacle[0]),np.ptp(obstacle[1]))),
                criteria=dict(range_error_m=.03,rays_per_scan=3,near_m=1.,front_m=.5,
                              half_strip_m=.18,min_moving_mps=.05,max_pose_gap_ms=60),cars={})
    for i,body in cars.items():
        gap=distance(body,obstacle)
        item=hits(out,i,poses[:,i-1,:],stamps,panel,spec)
        zero=np.flatnonzero(gap==0)
        item.update(min_gap_m=float(gap.min()), closest_ns=int(stamps[gap.argmin()]),
                    zero_gap_samples=len(zero), first_zero_ns=int(stamps[zero[0]]) if len(zero) else None)
        result['cars'][str(i)]=item
    result['moving_front_encounter']=any(c.get('moving_front_scans',0) for c in result['cars'].values())
    (out/'panel-audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    import sys
    for arg in sys.argv[1:]:
        print(json.dumps(measure(arg),ensure_ascii=False,allow_nan=False))
