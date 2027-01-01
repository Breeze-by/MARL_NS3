"""Screen historical qualified orders for sustained simultaneous waits. Offline only."""
import csv
from itertools import combinations
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from deploy_arrival import angle, signed_clearance, transform
from deploy_team import RUNS, OUT, write
from tools.exp02.analyze import poly_batch

ROBOTS = ('tb1', 'tb2', 'tb3')
NEAR = .50
WAIT = 3.


def episodes(t, mask):
    indices = np.flatnonzero(mask)
    split = (np.diff(indices) > 1) | (np.diff(t[indices]) > .15)
    return [(t[s[0]],t[s[-1]]) for s in np.split(indices, np.flatnonzero(split)+1) if len(s)]


def screen(row):
    case = RUNS/row['task']/row['case']
    audit = json.loads((case.parent/'audit'/f'{case.name}.json').read_text())
    window = audit['actual_window']
    if not audit['observed_window_qualified']:
        raise ValueError(case)
    nav = [yaml.safe_load((case/f'peer_nav2_{r}.yaml').read_text()) for r in ROBOTS]
    tol, = {n['controller_server']['ros__parameters'][stage]['xy_goal_tolerance']
            for n in nav for stage in ('goal_checker','FollowPath')}
    shape, = {n['local_costmap']['local_costmap']['ros__parameters']['footprint'] for n in nav}
    model = ET.parse(case/'effective_contact_robot.sdf')
    offset = model.findtext("model/link[@name='base_link']/pose").split()
    corners = np.array(json.loads(shape)) + np.array(offset[:2], dtype=float)
    walls = []
    for link in ET.parse(case/'effective_world.sdf').findall("world/model[@name='my_floor']/link"):
        x,y,_,_,_,yaw = map(float,link.findtext('pose').split())
        w,h,_ = map(float,link.findtext('collision/geometry/box/size').split())
        walls.append(transform(np.array([[-w,-h],[w,-h],[w,h],[-w,h]])/2,[x,y],yaw))

    samples = {}
    with (case.parent/'observe'/f'{case.name}.jsonl').open('rb') as f:
        for line in f:
            if line.startswith(b'{"kind":"model_states",'):
                event = json.loads(line)
                if event['clock_sim_ns'] is None:
                    continue
                g = event['clock_sim_ns']/1e9
                if window['start'] <= g <= window['end']:
                    samples[g] = event['models']
    t = np.array(sorted(samples))
    body, stopped, active = {}, {}, {}
    min_wall = (np.inf, None, None)
    for r in ROBOTS:
        states = [samples[g][r] for g in t]
        poses = np.array([(*s['position'][:2],angle(s['orientation'])) for s in states])
        body[r] = poly_batch(poses, corners)
        stopped[r] = np.array([np.hypot(*s['linear'][:2]) < .02 and abs(s['angular'][2]) < .05 for s in states])
        active[r] = np.zeros(len(t),bool)
        for goal in audit['actions'].values():
            if goal['robot']==r and goal['accepted']:
                end = np.inf if goal['observer_outcome']=='terminal_outside_window' else goal['terminal_g']
                active[r] |= (t>=goal['response_g']) & (t<end)
        gap = signed_clearance(body[r][:,None], np.asarray(walls)).min(axis=1)
        min_wall = min(min_wall, (gap.min(),r,t[gap.argmin()]))
    run = dict(task=row['task'],case=case.name,arm=row['arm'],tolerance_m=tol,samples=len(t),
               median_gap_s=round(np.median(np.diff(t)),5),max_gap_s=round(max(np.diff(t)),5),
               max_edge_gap_s=round(max(t[0]-window['start'],window['end']-t[-1]),5),
               wall_min_m=min_wall[0],wall_robot=min_wall[1],wall_g=min_wall[2])
    pairs = []
    for a,b in combinations(ROBOTS,2):
        gap = signed_clearance(body[a],body[b])
        near = gap <= NEAR
        busy = active[a] & active[b]
        still = stopped[a] & stopped[b]
        segments = episodes(t,near)
        waits = episodes(t,near & still & busy)
        longest = max(waits, key=lambda v:v[1]-v[0], default=(0.,0.))
        pairs.append(dict(task=row['task'],pair=a+'-'+b,min_peer_m=gap.min(),min_g=t[gap.argmin()],
                          near_episodes=len(segments),entries_from_outside=len(segments)-int(near[0]),
                          near_samples=near.sum(),near_both_active_samples=(near & busy).sum(),
                          near_both_moving_samples=(near & busy & ~stopped[a] & ~stopped[b]).sum(),
                          tight_samples=(gap<=.30).sum(),longest_wait_s=round(longest[1]-longest[0],5),
                          wait_start_g=longest[0] if waits else None,
                          suspected_stalls=sum(end-start>=WAIT for start,end in waits)))
    closest = min(pairs,key=lambda p:p['min_peer_m'])
    run.update(peer_min_m=closest['min_peer_m'],pair=closest['pair'],peer_g=closest['min_g'])
    return run,pairs


if __name__ == '__main__':
    runs, pairs = [], []
    with (OUT.parent/'radio30-fixed/results.csv').open() as f:
        for row in csv.DictReader(f):
            if row['qualified']=='True':
                run, pp = screen(row)
                runs.append(run)
                pairs.extend(pp)
    write('encounters/runs.csv',runs)
    write('encounters/pairs.csv',pairs)
    print('frames',sum(r['samples'] for r in runs),'runs',len(runs),'pairs',len(pairs))
    for field in ('near_episodes','entries_from_outside','near_samples','near_both_active_samples',
                  'near_both_moving_samples','tight_samples','suspected_stalls'):
        print(field,sum(p[field] for p in pairs), 'pair windows',sum(p[field]>0 for p in pairs))
    print(max(pairs,key=lambda p:p['longest_wait_s']))
