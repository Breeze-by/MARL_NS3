"""V4 SIL experiments with a distinct output directory. Host Python, new batch IDs only."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import time

from study.deploy05.run import run
from study.deploy05.matrix import LANES

HERE=Path(__file__).resolve().parent


def job(name,slot,profile,domain,*,snapshot=True,radio_test=None,stall_ms=0,
        budget=120,fault='none',calibrated=False,refresh=False,early=False,integrated=False,shared_turn=False):
    return dict(name=name,slot=slot,profile=profile,domain=domain,
                cores=14,cpu_start=0 if domain==61 else 20,
                sil=True,field=True,repair=True,joint=True,snapshot=snapshot,
                budget=budget,fault=fault,radio_test=radio_test,stall_ms=stall_ms,calibrated=calibrated,refresh=refresh,early=early,integrated=integrated,shared_turn=shared_turn)


def batch(name,groups):
    if not name.isalnum():
        raise ValueError('Use a new alphanumeric batch ID')
    with (HERE/(name+'.csv')).open('x',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(groups[0][0]))
        writer.writeheader()
        for group in groups:
            writer.writerows(group)
    def lane(jobs):
        for spec in jobs:
            run(**spec)
    with ThreadPoolExecutor(max_workers=len(groups)) as pool:
        tasks=[]
        for g in groups:
            if tasks:
                time.sleep(5)
            tasks.append(pool.submit(lane,g))
        for task in tasks:
            task.result()


def matrix(name,refresh=False,early=False,integrated=False,shared_turn=False):
    groups=[]
    for domain in (61,51):
        lane=[]
        for treatment in LANES[domain]:
            profile,_,slot=treatment.rpartition('-')
            lane.append(job(name+'-'+treatment,slot,profile or 'nominal',domain,refresh=refresh,early=early,integrated=integrated,shared_turn=shared_turn))
        groups.append(lane)
    if integrated and not shared_turn:
        # One full pool avoids sharing physical cores with either endurance job.
        for spec in groups.pop():
            spec.update(domain=61,cpu_start=0)
            groups[0].append(spec)
        return batch(name,groups)
    # Balance the same 15 cases on the two disjoint CPU sets.
    last=groups[0].pop()
    groups[1].append(job(last['name'],last['slot'],last['profile'],51,refresh=refresh,early=early,integrated=integrated,shared_turn=shared_turn))
    batch(name,groups)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('slot',help='x1..w3, matrix or clock')
    p.add_argument('--profile',default='nominal')
    p.add_argument('--domain',type=int,choices=(51,61),default=61)
    p.add_argument('--budget',type=int,default=120)
    p.add_argument('--fault',default='none')
    p.add_argument('--shared-turn',action='store_true')
    p.add_argument('--integrated',action='store_true')
    p.add_argument('--early',action='store_true')
    p.add_argument('--refresh',action='store_true')
    p.add_argument('--calibrated',action='store_true')
    a=p.parse_args()
    if a.shared_turn:
        a.integrated=True
    if a.integrated:
        a.early=True
    if a.early:
        a.refresh=True
    if a.slot=='matrix':
        matrix(a.name,a.refresh,a.early,a.integrated,a.shared_turn)
    elif a.slot=='clock':
        batch(a.name,[[job(a.name+'-'+mode,'w2','nominal',61,
                         snapshot=False,radio_test=mode,stall_ms=720,budget=35)
                      for mode in ('uncoupled','coupled')]])
    else:
        raise SystemExit(run(**job(a.name,a.slot,a.profile,a.domain,budget=a.budget,
                                    fault=a.fault,calibrated=a.calibrated,refresh=a.refresh,early=a.early,integrated=a.integrated,shared_turn=a.shared_turn)))
