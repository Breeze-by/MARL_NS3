"""Read the 12 qualified ROSORIN radio30-fixed runs. No publishers or closed-loop simulation."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
RUNS = REPO / 'local-runs'
OUT = HERE / 'deploy01'


def write(name, rows):
    with (OUT / name).open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0], lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def timing(case, audit):
    gate = json.loads((case/'controller/startup_gate.json').read_text())
    attempts = [e for e in gate['events'] if e['kind'] == 'decision_attempt']
    callbacks = [(e['callback_return_monotonic_ns'] - e['monotonic_ns']) / 1e6 for e in attempts]
    # Match by FIFO within each robot. Verify identity by stamped slot and robot-side acceptance.
    frames = {r: [] for r in ('tb1','tb2','tb3')}
    with (case/'wifi/txrx.csv').open() as f:
        for tx in csv.DictReader(f):
            if tx['flow'] in ('220','240','260'):
                frames['tb' + tx['dst']].append(tx)
    goals = []
    for robot in frames:
        sent = [g for g in gate['goal_submissions'] if g['robot'] == robot and g['admitted']]
        accepted = [e for e in audit['gateway']['robots'][robot]['ports']['motion']['events']
                    if e['kind'] == 'accepted']
        for goal, tx, ack in zip(sent, frames[robot], accepted, strict=True):
            a = audit['actions'][ack['uuid']]
            attempt = attempts[a['decision_id']-1]
            start = attempt['planned_sim_ns']
            if (a['robot'] != robot or a['token'] != goal['token'] or
                    not start <= int(tx['capture_ns']) <= int(tx['rx_ns']) <= ack['sim_ns'] < start+1e9):
                raise ValueError((case, robot, a, tx))
            host = (goal['monotonic_ns'] - attempt['monotonic_ns']) / 1e6
            wire = (int(tx['rx_ns']) - int(tx['capture_ns'])) / 1e6
            goals.append(dict(task=case.parent.name, robot=robot, uuid=ack['uuid'], sim_s=start/1e9,
                              host_to_submit_ms=host, tcp_sim_ms=wire, partial_slack_ms=1000-host-wire,
                              actual_accept_age_sim_ms=(ack['sim_ns']-start)/1e6))
    return callbacks, goals


def registration(case, last):
    config = json.loads((case.parent/'prepared'/f'{case.name}.business.json').read_text())
    with np.load(case/'controller/policy-trace'/f'{last:04}.npz') as snapshot:
        maps = {}
        for r in config['robots']:
            robot = r['name']
            key = robot+'_local_'
            if r['yaw'] != 0:
                raise ValueError('Expected aligned origins')
            center = np.array([r['x'],r['y']])
            origin = snapshot[key+'origin'] + center
            size = float(snapshot[key+'resolution'])
            grid = snapshot[key+'cells']
            points = origin + (np.argwhere(grid==100)[:,::-1] + .5) * size
            maps[robot] = center,origin,size,grid,points

    for name,(center,_,_,_,points) in maps.items():
        # Freeze the nominal overlap mask. Never remove an outlier because it drifted off the map.
        overlap = np.zeros(len(points), bool)
        other = []
        for peer,(_,origin,size,grid,occupied) in maps.items():
            if name == peer:
                continue
            x,y = np.floor((points-origin)/size).astype(int).T
            inside = (x>=0) & (x<grid.shape[1]) & (y>=0) & (y<grid.shape[0])
            overlap[inside] |= grid[y[inside],x[inside]] >= 0
            other.append(occupied)
        tree = cKDTree(np.vstack(other))
        points = points[overlap]
        for cm,deg in ((0,0),(1,0),(0,1),(1,1),(3,2),(5,5),(10,10)):
            directions = [(cm,0),(-cm,0),(0,cm),(0,-cm)] if cm else [(0,0)]
            for angle in ([deg,-deg] if deg else [0]):
                c,s = np.cos(np.radians(angle)),np.sin(np.radians(angle))
                turned = (points-center) @ np.array([[c,s],[-s,c]]) + center
                for dx,dy in directions:
                    placed = turned + np.array([dx,dy]) / 100
                    error = tree.query(placed)[0]
                    shift = np.linalg.norm(placed-points,axis=1)
                    yield dict(task=case.parent.name,case=case.name,decision=last,robot=name,
                               offset_cm=cm,dx_cm=dx,dy_cm=dy,yaw_deg=angle,
                               samples=len(points),p95_displacement_m=np.percentile(shift,95),
                               p95_peer_distance_m=np.percentile(error,95),
                               peer_above_10cm_fraction=np.mean(error>.1))


def main():
    times, requests, alignment = [], [], []
    for row in csv.DictReader((HERE/'radio30-fixed/results.csv').open()):
        if row['qualified'] != 'True':
            continue
        case = RUNS/row['task']/row['case']
        audit = json.loads((case.parent/'audit'/f'{case.name}.json').read_text())
        callbacks, goals = timing(case,audit)
        if len(callbacks) != int(row['applied']) or len(goals) != len(audit['actions']):
            raise ValueError(case)
        times.append(dict(task=row['task'],case=case.name,arm=row['arm'],decisions=len(callbacks),
                          p95_host_ms=np.percentile(callbacks,95),max_host_ms=max(callbacks),
                          over_1s=sum(t>=1000 for t in callbacks),requests=len(goals),
                          min_partial_slack_ms=min(g['partial_slack_ms'] for g in goals),
                          max_nav_host_ms=row['max_control_work_host_ms']))
        requests.extend(goals)
        alignment.extend(registration(case,audit['decisions'][-1]['decision_id']))
    write('timing.csv',times)
    write('goals.csv',requests)
    write('alignment.csv',alignment)
    groups = {}
    for r in alignment:
        groups.setdefault((r['offset_cm'],abs(r['yaw_deg'])),[]).append(r)
    write('alignment-summary.csv', [dict(offset_cm=cm,angle_deg=deg,cases=len(rs),
        median_p95_shift_m=np.median([r['p95_displacement_m'] for r in rs]),
        median_p95_peer_m=np.median([r['p95_peer_distance_m'] for r in rs]),
        max_p95_peer_m=max(r['p95_peer_distance_m'] for r in rs),
        median_peer_above_10cm=np.median([r['peer_above_10cm_fraction'] for r in rs]))
        for (cm,deg),rs in groups.items()])


if __name__ == '__main__':
    main()
