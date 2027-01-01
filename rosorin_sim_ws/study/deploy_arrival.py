"""Measure sampled footprint margins and goal error after a closed ROSORIN order."""
from itertools import combinations
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from deploy_team import RUNS, OUT, write

sys.path.insert(0, str(RUNS.parent))
from tools.exp02.analyze import angle, signed_clearance, transform


def measures(folder, *, diagnostic=False):
    plan = json.loads((folder/'plan.json').read_text())
    slot, = plan['slots']
    case = folder / slot['identity']
    audit = json.loads((folder/'audit'/f'{case.name}.json').read_text())
    if plan['rosorin']['robot'] != 'ROSOrin_Mecanum' or audit['observed_window_qualified'] == diagnostic:
        raise ValueError('Expected matching ROSORIN qualification and analysis mode')
    scope = 'unqualified_diagnostic' if diagnostic else 'qualified_window'
    names = ('tb1','tb2','tb3')
    nav = [yaml.safe_load((case/f'peer_nav2_{r}.yaml').read_text()) for r in names]
    tol = {n['controller_server']['ros__parameters'][stage]['xy_goal_tolerance']
           for n in nav for stage in ('goal_checker','FollowPath')}
    tolerance, = tol
    footprint, = {n['local_costmap']['local_costmap']['ros__parameters']['footprint'] for n in nav}
    model = ET.parse(case/'effective_contact_robot.sdf')
    offset = list(map(float,model.findtext("model/link[@name='base_link']/pose").split()))[:2]
    footprint = np.array(json.loads(footprint)) + offset
    walls = []
    for wall in ET.parse(case/'effective_world.sdf').findall("world/model[@name='my_floor']/link"):
        x,y,_,_,_,yaw = map(float,wall.findtext('pose').split())
        w,h,_ = map(float,wall.findtext('collision/geometry/box/size').split())
        walls.append(transform(np.array([[-w,-h],[w,-h],[w,h],[-w,h]])/2,[x,y],yaw))
    window = audit['actual_window']
    samples, success, feedback = {}, {}, {}
    starts = json.loads((folder/'prepared'/f'{case.name}.business.json').read_text())['robots']
    origins = {r['name']:np.array([r['x'],r['y']]) for r in starts if r['yaw']==0.0}
    with (folder/'observe'/f'{case.name}.jsonl').open('rb') as f:
        for line in f:
            if not line.startswith((b'{"kind":"model_states",',b'{"kind":"status",',b'{"kind":"feedback",')):
                continue
            event = json.loads(line)
            if event['clock_sim_ns'] is None:
                continue
            t = event['clock_sim_ns']/1e9
            if event['kind'] == 'feedback' and event['goal_id'] not in success:
                if event['frame_id'] != 'map':
                    raise ValueError('Expected local map feedback')
                feedback[event['goal_id']] = event
            elif event['kind'] == 'status':
                for row in event['statuses']:
                    if row['status']==4:
                        success.setdefault(row['goal_id'],t)
            elif event['kind']=='model_states' and window['start']-.2 <= t <= window['end']+.2:
                samples[t] = event['models']
    stamps = np.array(sorted(samples))
    active = (stamps>=window['start']) & (stamps<=window['end'])
    positions, polygons = {}, {}
    for robot in names:
        states = [samples[t][robot] for t in stamps]
        positions[robot] = np.array([s['position'][:2] for s in states])
        polygons[robot] = np.array([transform(footprint,s['position'][:2],angle(s['orientation']))
                                    for s in states])[active]
    # Distance to full unpadded Nav2 rectangle, including wheel extents.
    wall_min = min(signed_clearance(p[:,None],np.array(walls)).min() for p in polygons.values())
    pair_min = min(signed_clearance(p,q).min() for p,q in combinations(polygons.values(),2))
    arrivals = []
    for uid,goal in audit['actions'].items():
        if goal['observer_outcome']!='succeeded':
            continue
        t = success[uid]
        idx = np.searchsorted(stamps,t)
        if idx == 0 or idx == len(stamps):
            raise ValueError(f'Missing poses around success {uid}')
        robot = goal['robot']
        xy = [np.interp(t,stamps,v) for v in positions[robot].T]
        fb = feedback[uid]
        source = fb['source_sim_ns']/1e9
        estimate = origins[robot]+fb['position'][:2]
        sampled = [np.interp(source,stamps,v) for v in positions[robot].T]
        arrivals.append(dict(scope=scope,robot=robot,uuid=uid,success_s=t,bracket_start_s=stamps[idx-1],
                             bracket_end_s=stamps[idx],goal_x=goal['goal'][0],goal_y=goal['goal'][1],
                             last_feedback_s=source,feedback_error_m=np.linalg.norm(estimate-goal['goal']),
                             feedback_to_gazebo_m=np.linalg.norm(estimate-sampled),
                             gazebo_x=xy[0],gazebo_y=xy[1],error_m=np.linalg.norm(xy-np.array(goal['goal']))))
    return arrivals,dict(scope=scope, task=folder.name,case=case.name,xy_goal_tolerance_m=tolerance,
                        active_samples=int(active.sum()),max_gap_s=max(np.diff(stamps[active])),
                        min_wall_m=float(wall_min),min_peer_m=float(pair_min),
                        actions=len(audit['actions']),successes=len(arrivals),
                        within_tolerance=sum(int(a['error_m']<=tolerance) for a in arrivals))


if __name__=='__main__':
    task = sys.argv[1]
    diagnostic = sys.argv[2:]==['--unqualified-diagnostic']
    rows, summary = measures(RUNS/task,diagnostic=diagnostic)
    if diagnostic:
        task += '-diagnostic'
    if rows:
        write(task+'-arrivals.csv',rows)
    (OUT/(task+'-clearance.json')).write_text(json.dumps(summary,indent=2)+'\n')
    print(summary)
