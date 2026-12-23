"""Read-only R92 admission checks. No robot, network replay or file writes."""
import argparse
from collections import defaultdict
import csv
import json
from statistics import fmean, median, quantiles

from tools.tb_wifi.radio import project
from .inputs import ROOT, START, TICK, QUEUE, read


def historical():
    """Compare the two recorded host-clock mappings, stratified by map and arm."""
    groups = defaultdict(list)
    with (ROOT/'results/tb-sync/intervals.csv').open() as stream:
        runs = {(r['task'],r['variant']):r for r in csv.DictReader(stream) if r['level']=='run'}
    for (task,variant),row in runs.items():
        if variant!='fine':
            continue
        ref = runs[task,'intervals']
        if any(row[k]!=ref[k] for k in ('arm','block','offered','offered_bytes','delivered')):
            raise ValueError(f'Unpaired replay {task}')
        groups[row['block'][0],row['arm']].append(
            float(row['tcp_p95_ms'])-float(ref['tcp_p95_ms']))
    expected = {('w','good'):10,('w','poor'):10,('w','weak'):10,
                ('x','good'):9,('x','poor'):9,('x','weak'):8}
    if {key:len(values) for key,values in groups.items()}!=expected:
        raise ValueError('Incomplete or unexpected tbw22 replay groups')
    print('Historical per-tick minus whole-window TCP P95 (simulation seconds)')
    for key,deltas in sorted(groups.items()):
        print(*key,len(deltas),'mean',f'{fmean(deltas)/1000:+.7f}',
              'max_abs',f'{max(map(abs,deltas))/1000:.7f}')


def online(task):
    """Compare admission against native records and vary host timestamps locally."""
    order = ROOT/'local-runs'/task
    plan = json.loads((order/'plan.json').read_bytes())
    slot, = plan['slots']
    profile = plan['tb_wifi']
    if profile.get('admission')!='r92-interval-v1':
        raise ValueError(f'{task}: expected R92 interval admission')
    case = order/slot['identity']
    end = json.loads((case/'t98-online.json').read_bytes())['bound_sim_ns']
    with (case/'wifi/anchors.csv').open() as stream:
        anchors = [(int(r['sim_ns']),int(r['monotonic_ns'])) for r in csv.DictReader(stream)]
    bounds = {g:(h,a,b) for (g,a),(h,b) in zip(anchors,anchors[1:]) if START<=g<end}
    spans = [b-a for g,(h,a,b) in bounds.items() if h-g==TICK]
    # For each interval in isolation, delay its right callback by the observed
    # p95-minus-median host span. Captures stay fixed. No extra traffic is sent.
    lag = int(quantiles(spans,n=100)[94]-median(spans))
    with (case/'wifi/txrx.csv').open() as stream:
        native = {int(r['id']):int(r['capture_ns']) for r in csv.DictReader(stream)
                  if int(r['channel']) and START<=int(r['capture_ns'])<end}
    shifts = []
    for match in QUEUE.finditer(read(case/'ros-delay-queue.json')):
        seq,m,g,observed = map(int,match.groups())
        if seq not in native:
            continue
        h,a,b = bounds[g]
        expected = project(g,h,a,b,m)
        if not expected==observed==native.pop(seq)==project(g,h,2*a,2*b,2*m):
            raise ValueError(f'{task}: admission or uniform host dilation mismatch at {seq}')
        shifts.append(expected-project(g,h,a,b+lag,m))
    if native or not shifts:
        raise ValueError(f'{task}: missing business records')
    print(task,case.name,profile['mode'],profile.get('release','global-fifo'),
          'admission_and_2x_host_scale PASS','frames',len(shifts))
    print(task,'local_sensitivity','host_lag_s',lag/1e9,
          'sim_shift_p95_s',quantiles(shifts,n=100)[94]/1e9)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tasks',nargs='*',default=['tbwi2301','tbwi2302','tbwi2303'],
                        help='Completed R92 order names under local-runs/')
    args = parser.parse_args()
    historical()
    for name in args.tasks:
        online(name)
