"""Reconstruct observed gateway timing and fixed MR3 replay inputs for tbw22.

The R92 callback relaying /clock is independent of the clock read at admission.
Interpolate host monotonic admission between its neighboring clock callbacks,
clipped to the recorded tick. This is not a measured radio/source timestamp.
"""
import argparse
from bisect import bisect_left
from collections import Counter
import csv
import json
from pathlib import Path
import re
from struct import Struct
import subprocess
import zlib

from tools.tb_t98.protocol import HEADER, MAGIC, VERSION
from tools.tb_wifi.pcap import replay


ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT/'local-runs/tbsync22/inputs'
START = 20_000_000_000
TICK = 10_000_000
FIRST,LAST = 24_950_000_000,26_100_000_000
BATCH = Struct('!QI9d')
# Original and projected G, host admission, left and right monotonic anchors,
# then number of stored MR3 bytes (header alone means fill the body with zeros).
FRAME = Struct('!QQQQQI')
CLOCK = re.compile(rb'"kind": "actual_R_clock_relayed_C", [^{}]*"gazebo_ns": (\d+), "R_callback_capture_monotonic_ns": (\d+)')
ARRIVAL = re.compile(rb'"kind": "destination_complete_message", [^{}]*"meta": (\{[^{}]*\}), "rpc_id": (\d+),')
QUEUE = re.compile(rb'\{"sequence": (\d+), [^{}]*?"capture_monotonic_ns": (\d+), "capture_sim_ns": (\d+), [^{}]*?"wifi_admit_ns": (\d+),')


def read(path):
    if path.is_file():
        return path.read_bytes()
    with subprocess.Popen(['zstd','-qdc',str(path)+'.zst'],stdout=subprocess.PIPE) as proc:
        raw = proc.stdout.read()
        if proc.wait()!=0:
            raise ValueError(f'Incomplete archive {path}')
    return raw


def cases():
    with (ROOT/'results/tb-wifi/attempts.csv').open() as stream:
        return [ROOT/'local-runs'/r['task']/r['case'] for r in csv.DictReader(stream)
                if r['used_with_supplement']=='True' and r['arm']!='d0']


def boundaries(raw):
    # The gateway writes one large compact JSON document. Extract just its
    # clock and destination records and validate counts against native TCP.
    times = [(int(g),int(t)) for g,t in CLOCK.findall(raw)]
    anchors = {}
    for g,t in times:
        anchors.setdefault(g,t)
    known = list(anchors)
    if any(a>b or x>=y for (a,x),(b,y) in zip(times,times[1:])):
        raise ValueError('Clock rollback in original gateway')
    def boundary(g):
        if g in anchors:
            return anchors[g]
        j = bisect_left(known,g)
        if not 0<j<len(known):
            raise ValueError(f'Cannot interpolate unbracketed G{g/1e9}')
        a,b = known[j-1],known[j]
        return anchors[a]+(g-a)*(anchors[b]-anchors[a])//(b-a)
    return boundary,anchors,len(times)-len(anchors)


def project(g,wall,left,right):
    if right<=left:
        raise ValueError('Empty gateway clock interval')
    offset = (wall-left)*TICK//(right-left)
    return g+min(TICK-1,max(0,offset))


def headers(raw,session):
    for i,(meta,rpc) in enumerate(ARRIVAL.findall(raw),1):
        m = json.loads(meta)
        if m['native_id']!=i or m['session_id']!=session:
            raise ValueError('Unexpected gateway order or session')
        yield HEADER.pack(MAGIC,VERSION,m['tcp_channel'],m['sender'],m['receiver'],session,
                          m['flow'],i,m['tcp_sequence'],int(rpc),m['endpoint_capture_monotonic_ns'],
                          m['source_stamp_ns'],m['tcp_bytes']-HEADER.size)


def reconstruct(case):
    wifi = case/'wifi'
    summary = json.loads((wifi/'summary.json').read_bytes())
    end = json.loads((case/'t98-online.json').read_bytes())['bound_sim_ns']
    raw = read(case/'network-gateway.json')
    boundary,anchors,repeated = boundaries(raw)
    mr3 = list(headers(raw,summary['session']))
    del raw
    queue = QUEUE.finditer(read(case/'ros-delay-queue.json'))
    clip = {step:(xyz,batch) for step,xyz,batch in replay(wifi/'replay.bin')}
    counts,short = Counter(),Counter()
    batches = []
    index = previous = previous_wall = previous_target = 0
    with (wifi/'mobility.csv').open() as stream:
        for row in csv.DictReader(stream):
            target,n = int(row['step_ns']),int(row['frames'])
            xyz = tuple(float(row[f'tb{i}_{k}']) for i in (1,2,3) for k in 'xyz')
            original = clip.pop(target,None)
            if original and (xyz!=original[0] or n!=len(original[1])):
                raise ValueError('Replay differs from observed positions or batch size')
            batch = []
            for j in range(n):
                i,wall,g,stamp = map(int,next(queue).groups())
                if i!=index+1 or wall<previous_wall or not previous_target<=stamp<=target:
                    raise ValueError(f'Unexpected admission sequence at {i}')
                index,previous_wall = i,wall
                packet = mr3[i-1]
                if original:
                    original_ns,data = original[1][j]
                    if original_ns!=stamp or data[:HEADER.size]!=packet or len(data)!=HEADER.size+HEADER.unpack_from(packet)[-1]:
                        raise ValueError(f'Replay bytes do not match original MR3 frame {i}')
                    packet = data
                projected,left,right = stamp,0,0
                if START<=stamp<end and not int(row['drain']):
                    if stamp!=g or g%TICK:
                        raise ValueError(f'Unaligned active capture at {i}')
                    left,right = boundary(g),boundary(g+TICK)
                    projected = project(g,wall,left,right)
                    for stat in ((counts,short) if original and FIRST<=stamp<LAST else (counts,)):
                        stat['frames'] += 1
                        stat['before_left'] += wall<left
                        stat['after_right'] += wall>=right
                        stat['missing_anchor'] += g not in anchors or g+TICK not in anchors
                        stat['long_step_frames'] += right-left>60_000_000
                        stat['at_horizon'] += stamp==target
                        stat['after_horizon'] += projected>target
                        stat['max_host_step_ns'] = max(stat['max_host_step_ns'],right-left)
                if projected<previous or projected//TICK!=stamp//TICK:
                    raise ValueError(f'Projected time changed tick or order at {i}')
                previous = projected
                batch.append((stamp,projected,wall,left,right,packet))
            batches.append((target,xyz,batch))
            previous_target = target
    if clip or next(queue,None) is not None or index!=len(mr3) or index!=summary['frames_in']:
        raise ValueError('Incomplete replay, clock or gateway table')
    # Verify the native receive ledger by ID, including the original CRC
    # for the excerpt where complete bytes were saved.
    entries = [None]+[f for _,_,batch in batches for f in batch]
    with (wifi/'txrx.csv').open() as stream:
        for item in csv.DictReader(stream):
            i = int(item['id'])
            stamp,_,_,_,_,packet = entries[i]
            h = HEADER.unpack_from(packet)
            if ((stamp,h[6],h[3],h[4],h[2],h[8],HEADER.size+h[-1])!=tuple(
                    int(item[k]) for k in ('capture_ns','flow','src','dst','channel','seq','bytes'))
                    or len(packet)>HEADER.size and zlib.crc32(packet)!=int(item['crc32'])):
                raise ValueError(f'TCP ledger differs from input {i}')
            entries[i] = None
    if any(entries):
        raise ValueError('Missing native TCP receipts')
    info = dict(task=case.parent.name,case=case.name,mode=summary['mode'],seed=summary['seed'],
                session=summary['session'],drain_at_ns=summary['drain_ns'],end_ns=end,
                total_frames=index,total_batches=len(batches),
                replay_frames=sum(len(b) for t,_,b in batches if FIRST<=t<=LAST),
                repeated_clock_anchors=repeated,autonomy=dict(counts),clip=dict(short))
    return batches,info


def save(case):
    stem = CACHE/case.parent.name
    batches,info = reconstruct(case)
    with stem.with_suffix('.bin').open('xb') as stream:
        for target,xyz,batch in batches:
            stream.write(BATCH.pack(target,len(batch),*xyz))
            for stamp,projected,wall,left,right,packet in batch:
                stream.write(FRAME.pack(stamp,projected,wall,left,right,len(packet)))
                stream.write(packet)
    with stem.with_suffix('.json').open('x') as stream:
        json.dump(info,stream,indent=2)
    return info


def load(case,full=False):
    case = Path(case)
    stem = CACHE/case.parent.name
    info = json.loads(stem.with_suffix('.json').read_bytes())
    if info['task']!=case.parent.name or info['case']!=case.name:
        raise ValueError('Wrong cached case')
    output = []
    with stem.with_suffix('.bin').open('rb') as stream:
        for _ in range(info['total_batches']):
            target,n,*xyz = BATCH.unpack(stream.read(BATCH.size))
            rows = []
            for _ in range(n):
                stamp,projected,_,_,_,size = FRAME.unpack(stream.read(FRAME.size))
                packet = stream.read(size)
                if len(packet)!=size:
                    raise ValueError('Incomplete input')
                rows.append((stamp,projected,packet))
            if full or FIRST<=target<=LAST:
                output.append((target,tuple(xyz),rows))
    return output,dict(info,layer='full' if full else 'clip')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true',help='Write missing input caches without launching ns-3')
    parser.add_argument('--tasks',nargs='+')
    args = parser.parse_args()
    selected = [c for c in cases() if not args.tasks or c.parent.name in args.tasks]
    if args.tasks and set(args.tasks)!={c.parent.name for c in selected}:
        parser.error('Expected qualified tbw22 Wi-Fi tasks')
    if args.write:
        CACHE.mkdir(parents=True,exist_ok=True)
    for case in selected:
        if args.write and not (CACHE/(case.parent.name+'.json')).exists():
            info = save(case)
            print(case.parent.name,info['total_frames'],info['autonomy'],flush=True)
        else:
            print(case.parent.name)
