"""Summarize deployment trials in this batch. Run from rosorin_sim_ws as a module."""
import csv
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

from nav.configure import FOOTPRINT
from study.deploy_team import RUNS, write
sys.path.insert(0,str(RUNS.parent))
from tools.exp02.analyze import signed_clearance, transform

NAV = Path(__file__).resolve().parents[1]/'nav'
SINGLE = ('x1f1a2.4lyoef','x1f1a2.AN2RlA','x1f1a2.ZlkK4L','w1f1a2.ZYYnfZ',
          'z1f1a2.tFA8Ag','z1f1a2.EYZ1cL')


def timing(folder):
    log = (folder/'nav.log').read_text()
    cycles = re.findall(r'Nav2 timing cycles=(\d+) missed=(\d+) host_late=(\d+) max_gap_ns=(\d+) max_work_us=(\d+)',log)
    if not cycles:
        return {}
    n, missed, late, gap, work = np.array(cycles, dtype=int).T
    return dict(cycles=n.sum(),missed=missed.sum(),host_late=late.sum(),
                max_gap_ms=gap.max()/1e6,max_work_ms=work.max()/1e3)


def single(folder):
    r = json.loads((folder/'run.json').read_text())
    score = json.loads((folder/'coverage.json').read_text())
    requested = ET.parse(folder/'scene.world').findtext('world/physics/real_time_factor')
    seconds = (r['end_ns']-r['start_ns'])*1e-9
    return dict(run=folder.name,requested=requested,sim_s=round(seconds,2),
                rtf=round(seconds/r['wall_s'],3),reason=r['end_reason'],
                T95_s=score['T95_s'],T98_s=score['T98_s'],valid=score['quality_valid_samples'],
                samples=score['samples'],contacts=len(r['contacts']),latched=r['stopped'],
                max_decision_ms=round(max(s['compute_s'] for s in r['steps'])*1000,1),
                **timing(folder))


def clearance(folder):
    world = ET.parse(folder/'scene.world').find('world')
    offset = list(map(float,world.findtext("model[@name='tb1']/link[@name='base_link']/pose").split()))[:2]
    fp = np.array(json.loads(FOOTPRINT))+offset
    obstacles = []
    for box in world.findall('model'):
        if box.get('name') in ('tb1','floor'):
            continue
        x,y,z,_,_,yaw = map(float,box.findtext('pose').split())
        w,h,_ = map(float,box.findtext('link/collision/geometry/box/size').split())
        obstacles.append(transform(np.array([[-w,-h],[w,-h],[w,h],[-w,h]])/2,[x,y],yaw))
    track = np.genfromtxt(folder/'track.csv',delimiter=',',names=True)
    poses = np.array([transform(fp,[r['x'],r['y']],r['yaw']) for r in track])
    return float(signed_clearance(poses[:,None],np.array(obstacles)).min())


def targets(folder):
    result = folder/'result.json'
    if not result.exists():
        yield dict(run=folder.name,status='no_result')
        return
    r = json.loads(result.read_text())
    codes = folder/'exit.log'
    common = dict(run=folder.name, scene=r['scene'], planner=r.get('planner','smac'),
                  exits=' '.join(l.split()[1] for l in codes.read_text().splitlines()) if codes.exists() else '',
                  latched=r['stop_latched'],contacts=len(r['contacts']))
    if not r['results']:
        yield dict(**common,status='incomplete')
        return
    metrics = timing(folder)
    if any('truth_error_m' in row for row in r['results']):
        metrics['sample_min_m'] = round(clearance(folder),5)
    for step,row in enumerate(r['results'],1):
        yield dict(**common,step=step,**row,**(metrics if step==1 else {}))


if __name__=='__main__':
    write('solo.csv',[single(NAV/('solo-'+s)) for s in SINGLE])
    rows = [row for f in sorted(NAV.glob('test-*.*')) for row in targets(f)]
    keys = dict.fromkeys(k for row in rows for k in row)
    write('navigation.csv',[keys | row for row in rows])
