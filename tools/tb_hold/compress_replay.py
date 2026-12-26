"""Re-send the short, complete MR3 recordings to a fresh ns-3.40 worker twice.

From the project root: /usr/bin/python3 -B -m tools.tb_hold.compress_replay
No ROS nodes, robot simulation, synthetic business payloads or policy calls.
Original first-step frames admitted before G24.95 are common warm-up. The
window ends at the last saved step (usually G26.10). Keep interference on
while in-flight TCP bytes finish, holding final recorded positions. Timings
include those receipts, not CPU codec cost or the DDS publication path.
"""
import csv
import json
from pathlib import Path
from statistics import fmean
from unittest.mock import patch

from tools.tb_comm.limits import with_limits
from tools.tb_compact import codec
from tools.tb_t98.protocol import HEADER
from tools.tb_wifi import calibrate, pcap, radio
from tools.tb_wifi.evidence import GOALS, MAPS
from .paired import write


ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT/'local-runs'
RESULTS = ROOT/'results'
START = 24_950_000_000
MASKS = (30,50,70)
SHARED = (33,53,73)
COSTS = (25,45,65)


def transfer(directory, row, batches, originals, compact):
    def verify(ident, packet):
        restored = codec.decode(packet) if compact else packet
        if restored!=originals[ident]:
            raise ValueError(f'{directory}: MR3 reconstruction failed at {ident}')

    # Keep the existing step/IPC gate and byte comparison. Add a second
    # comparison on the decoded receiver bytes and keep the UDP sender active.
    run = with_limits(calibrate.run,[
        ('session, batches):','session, batches, verify):'),
        ('received[ident] = t','verify(ident, packet)\n                    received[ident] = t'),
        ('step(target,xyz,[],True)','step(target,xyz,[])')])
    with patch.object(calibrate,'WORKER',radio.ONLINE_EXE):
        stats = run(directory,'replay:'+row['arm'],int(row['wifi_seed']),int(row['session']),
                    batches,verify)
    native = json.loads((directory/'summary.json').read_bytes())
    if (not native['clean'] or native['frames_out']!=len(originals)
            or native['offset_ns']!=3_000_000_000 or native['load_mbps']!=(240 if row['arm']=='load:240' else 0)):
        raise ValueError(f'{directory}: incomplete transfer or wrong native profile')
    return stats


def air(directory, cutoff):
    """Count each AP/robot PPDU start once, including ACKs and retries, not the competitor."""
    last = None
    size = time = 0
    with (directory/'trace.csv').open() as stream:
        for line in stream:
            if ',PhyTxPsduBegin,' not in line:
                continue
            row = line.split(',',23)
            if row[3]=='4' or row[19]==last or not START<=int(row[1])<cutoff:
                continue
            last = row[19]
            size += int(row[20])
            time += int(row[22])
    return dict(psdu_bytes=size,tx_airtime_ms=time/1e6)


def trial(row, directory, batches, originals, compact):
    cutoff = batches[-1][0]
    if compact:
        batches = [(step,pos,[(t,codec.encode(body) if t>=START else body) for t,body in group])
                   for step,pos,group in batches]
    transfer(directory,row,batches,originals,compact)
    base = {k:row[k] for k in ('task','case','block','arm','wifi_seed','session')}
    base.update(codec='zlib1' if compact else 'raw',start_g=START/1e9,end_g=cutoff/1e9)
    received = []
    keys = []
    with (directory/'txrx.csv').open() as stream:
        for item in csv.DictReader(stream):
            t,rx,flow,ident,size,ch = (int(item[k]) for k in ('capture_ns','rx_ns','flow','id','bytes','channel'))
            if ch==0 or not START<=t<cutoff:
                continue
            latency = (rx-t)/1e6
            received.append((flow,latency,size,rx<cutoff,len(originals[ident])>size))
            if flow in GOALS:
                keys.append(dict(base,robot=f'tb{ch}',mr3=ident,flow=flow,bytes=size,
                                 admitted_g=t/1e9,received_g=rx/1e9,delay_ms=latency))
    data = dict(base,verified_frames=len(originals),frames=len(received),
                received_by_end=sum(r[3] for r in received),compressed_frames=sum(r[4] for r in received),
                mr3_bytes=sum(r[2] for r in received),**air(directory,cutoff))
    for prefix,flows in (('',None),('goal_',GOALS),('mask_',MASKS),('map_',MAPS),
                         ('costmap_',COSTS),('shared_',SHARED)):
        selected = [r for r in received if flows is None or r[0] in flows]
        times = sorted(r[1] for r in selected)
        if prefix:
            data[prefix+'frames'] = len(times)
            data[prefix+'mr3_bytes'] = sum(r[2] for r in selected)
        data[prefix+'mean_ms'] = fmean(times) if times else None
        data[prefix+'p95_ms'] = times[(95*len(times)-1)//100] if times else None
        data[prefix+'max_ms'] = times[-1] if times else None
    return data,keys


def main():
    root = RUNS/'tbcr25'
    root.mkdir()
    cases,goals = [],[]
    with (RESULTS/'tb-wifi-motion/single/attempts.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['arm'] not in ('good','load:240') or row['state']!='AUDITED':
                continue
            source = RUNS/row['task']/row['case']/'wifi/replay.bin'
            batches = list(pcap.replay(source))
            originals = {HEADER.unpack_from(p)[7]:p for _,_,group in batches for _,p in group}
            for compact in (False,True):
                directory = root/row['task']/('zlib1' if compact else 'raw')
                data,key = trial(row,directory,batches,originals,compact)
                cases.append(data)
                goals.extend(key)
    output = RESULTS/'tb-traffic'
    output.mkdir(exist_ok=True)
    write(output/'replay.csv',cases)
    write(output/'replay-goals.csv',goals)


if __name__=='__main__':
    main()
