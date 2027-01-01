"""Offline B bottleneck audit. Run only after the fleet observer and gateway exit.

python3 -B -m study.campaign03.encounter_audit study/campaign03/challenge-b6
"""
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

from drive.model import BASE
from nav.configure import FOOTPRINT

NS = 10**9
CORNERS = json.loads(FOOTPRINT)
# Physical limits of wall_004 in the B fixture. Never imported by mission code.
WEST, EAST = -1.60, 2.90


def extent(pose):
    x, _, yaw, _ = pose
    c, s = math.cos(yaw), math.sin(yaw)
    xs = [x+(u+BASE[0])*c-(v+BASE[1])*s for u,v in CORNERS]
    return min(xs), max(xs)


def sample(track, events, t):
    stamp, body = min(track, key=lambda row: abs(row[0]-t))
    status = {}
    for at,i,kind,*args in events:
        if at>t:
            continue
        if kind=='goal':
            status[i] = [args[0]['seq'], 'issued']
        elif kind in ('succeeded','canceled','aborted','rejected','refused','traffic'):
            status[i] = args if kind=='traffic' else [args[0],kind]
    return dict(target_ns=t, sample_ns=stamp, positions_x_y_yaw_speed=body,
                last_vehicle_event=status)


def radio_report(out):
    folder = out/'wifi'
    config = json.loads((folder/'worker.json').read_text())['config']
    totals = json.loads((folder/'summary.json').read_text())
    closed = json.loads((folder/'exit.json').read_text())
    with (folder/'txrx.csv').open() as f:
        frames = list(csv.DictReader(f))
    native = {int(r['id']):tuple(int(r[k]) for k in ('rx_ns','src','dst','channel')) for r in frames}
    ledger = [json.loads(row) for row in (out/'deliveries.jsonl').read_text().splitlines()]
    delivered = [v[0] for v in ledger]
    mismatch = [idx for idx,_,rx,_,src,dst,_,_ in ledger
                if native.get(idx)!=(rx,src,dst,src or dst)]
    exact = (not mismatch and len(frames)==len(native)==len(ledger)==len(set(delivered))
             ==totals['frames_in']==totals['frames_out'])
    return dict(backend=config['backend'], wmm=config['fixed_wmm'],
                clean=totals['clean'] and closed['clean'], matched=exact,
                frames_in=totals['frames_in'], frames_out=totals['frames_out'],
                native=len(frames),ledger=len(ledger),mismatched=mismatch,
                per_kind=dict(Counter(e[6] for e in ledger)))


def measure(out):
    out = Path(out)
    order = json.loads((out/'order.json').read_text())
    exits = json.loads((out/'exit.json').read_text())
    trial = json.loads((out/'trial.json').read_text())
    track = json.loads((out/'physical.json').read_text())
    if order['case']!='b1f1a2' or not order['starts']['1'][0]<WEST<EAST<order['starts']['3'][0]:
        raise ValueError('Expected the B challenge with car 1 west and car 3 east')
    if not {'gazebo','observer'}<=exits.keys() or not track:
        raise ValueError('Missing process closure or independent observer data')
    start,end = trial['start'],trial['end']
    cutoff = start+120*NS
    first = third = None
    reentries = set()
    for t,row in track:
        if not start<=t<=end:
            continue
        if extent(row[0])[0]>EAST:
            if first is None:
                first=t
        elif first is not None:
            reentries.add(1)
        if extent(row[2])[1]<WEST:
            if third is None:
                third=t
        elif third is not None:
            reentries.add(3)
    both = max(first,third) if first is not None and third is not None else None
    report = dict(order=order, reason=trial['reason'], start_ns=start,end_ns=end,
                  elapsed_s=(end-start)/NS,
                  cutoff_120=sample(track,trial['events'],cutoff) if cutoff<=end else None,
                  final=sample(track,trial['events'],end), process_exit=exits,
                  first_full_cross_east_ns=first,third_full_cross_west_ns=third,
                  dual_clear_elapsed_s=(both-start)/NS if both is not None else None,
                  reentered=sorted(reentries),
                  dual_clear_within_120=both is not None and both<=cutoff and not reentries,
                  radio=radio_report(out),cars=trial['cars'])
    (out/'challenge-audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


if __name__=='__main__':
    for folder in sys.argv[1:]:
        result=measure(folder)
        print(folder,json.dumps({k:result[k] for k in (
            'reason','first_full_cross_east_ns','third_full_cross_west_ns',
            'dual_clear_elapsed_s','dual_clear_within_120','reentered','radio')}))
