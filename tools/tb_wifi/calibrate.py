"""Drive only the isolated ns-3 worker. Never launch ROS, Gazebo or a robot.

load uses measured D0 frame sizes, times and trajectories with synthetic bytes.
probe sends isolated test frames at known distances. replay uses the exact
captured MR3 bytes and 3-D positions of a separately completed Wi-Fi case.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import resource
import statistics
import struct
import subprocess
import time

from tools.tb_t98.protocol import HEADER, MAGIC, VERSION, ROUTES, channel_for
from .pcap import replay


ROOT = Path(__file__).resolve().parents[2]
DEV = ROOT/'local-runs/tbwdev22'
TEMPLATE = ROOT/'local-runs/tbr21s01/w1f1a2'
WORKER = DEV/'native/wifi-link'
PAIR, XYZ = struct.Struct('!QI'), struct.Struct('!9d')
NS = 1_000_000_000
TICK = NS//100
DRAIN = 1 << 63
END = 0xffffffff


def loads():
    """D0 captures in [20,28). Use no reference state other than radio positions."""
    with subprocess.Popen(['zstd','-qdc',TEMPLATE/'ros-delay-queue.json.zst'],stdout=subprocess.PIPE) as p:
        queue = json.load(p.stdout)
        if p.wait()!=0:
            raise ValueError('Incomplete reference queue')
    timeline = defaultdict(list)
    for row in queue['frames']:
        stamp = row['capture_sim_ns']
        if 20*NS <= stamp < 28*NS:
            timeline[stamp].append((row['flow'],row['tcp_bytes'],row['rpc_id']))
    positions = defaultdict(list)
    with (TEMPLATE/'trajectories.csv').open() as track:
        for r in csv.DictReader(track):
            t = round(float(r['sim_s'])*NS)
            if 20*NS <= t < 28*NS:
                if r['robot'] != f'tb{len(positions[t])//3+1}':
                    raise ValueError('Unexpected robot ordering')
                positions[t].extend((float(r['x']),float(r['y']),.15))
    return timeline,positions


def probes():
    # Same height as AP. Each doubling of free-space range costs 6.02 dB.
    xyz = (2.,0.,1.5, 0.,4.,1.5, -8.,0.,1.5)
    timeline = {}
    for k,size in enumerate((100,600,1400)):
        for j,flow in enumerate((33,53,73)):
            timeline[25*NS+(3*k+j)*120_000_000] = [(flow,size,0)]
    # The fourth stream is a supervisor-only control, independent of radio.
    timeline[25*NS].append((89,100,0))
    return timeline,{20*NS:xyz}


def synthetic(inputs,session):
    timeline,positions = inputs
    seq = Counter()
    ident = 0
    xyz = positions[20*NS]
    for target in range(NS,20*NS+1,NS):
        yield target,xyz,[]
    for t in range(20*NS,28*NS,TICK):
        xyz = positions.get(t,xyz)
        batch = []
        for flow,size,rpc in timeline.get(t,[]):
            ident += 1
            src,dst = ROUTES[flow]
            channel = channel_for(flow)
            seq[channel,src] += 1
            size -= HEADER.size
            rpc = ((session<<32) | (rpc & END)) if rpc else 0
            packet = HEADER.pack(MAGIC,VERSION,channel,src,dst,session,flow,ident,
                                 seq[channel,src],rpc,t,t,size)
            batch.append((t,packet+(struct.pack('!Q',ident)*((size+7)//8))[:size]))
        yield t+TICK,xyz,batch
    if ident != sum(map(len,timeline.values())):
        raise ValueError('Reference contains a non-quantized capture')


def run(directory, mode, seed, session, batches):
    """Keep the step gate and check every returned byte, even on recovery."""
    directory.mkdir(parents=True)
    pending = {}
    sent = []
    received = {}
    start = time.monotonic()
    cpu = resource.getrusage(resource.RUSAGE_CHILDREN)
    with (directory/'worker.log').open('xb') as log, subprocess.Popen(
            [WORKER,mode,str(seed),str(session),directory],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=log) as p:
        try:
            if PAIR.unpack(p.stdout.read(PAIR.size)) != (0,0):
                raise ValueError('Worker not ready')

            def step(target,xyz,frames,drain=False):
                p.stdin.write(PAIR.pack(target | (DRAIN if drain else 0),len(frames))+XYZ.pack(*xyz))
                for stamp,packet in frames:
                    fields = HEADER.unpack_from(packet)
                    ident = fields[7]
                    if fields[5]!=session or len(packet)!=HEADER.size+fields[-1]:
                        raise ValueError('Bad input session or extent')
                    pending[ident] = packet
                    sent.append((ident,stamp,fields[6],len(packet)))
                    p.stdin.write(PAIR.pack(stamp,len(packet))+packet)
                p.stdin.flush()
                end,n = PAIR.unpack(p.stdout.read(PAIR.size))
                if end!=target:
                    raise ValueError('Worker advanced outside the requested step')
                for _ in range(n):
                    t,size = PAIR.unpack(p.stdout.read(PAIR.size))
                    packet = p.stdout.read(size)
                    ident = HEADER.unpack_from(packet)[7]
                    if packet!=pending.pop(ident) or t>target:
                        raise ValueError('MR3 content mismatch or receipt from the future')
                    received[ident] = t

            for target,xyz,frames in batches:
                step(target,xyz,frames)
            cutoff = target
            # A blocked flow may need exponential TCP retransmission time.
            deadline = (45*NS if mode.endswith('off') else cutoff+3*NS)
            while pending and target<deadline:
                target += 10*TICK
                step(target,xyz,[],True)
            p.stdin.write(PAIR.pack(target,END))
            p.stdin.close()
            if p.wait(timeout=20):
                raise RuntimeError(f'{mode}: see {directory}/worker.log')
        finally:
            if p.poll() is None:
                p.kill()

    elapsed = time.monotonic()-start
    finish = resource.getrusage(resource.RUSAGE_CHILDREN)
    result = json.loads((directory/'summary.json').read_bytes())
    if result['frames_in']!=len(sent) or result['frames_out']!=len(received):
        raise ValueError('IPC and native accounting differ')
    business = [(i,t,size) for i,t,f,size in sent if channel_for(f)]
    times = sorted(received[i]-t for i,t,_ in business if i in received)
    if times and times[0]<0:
        raise ValueError('Negative application latency')
    stats = dict(mode=mode,seed=seed,session=session,cutoff_ns=cutoff,final_ns=target,
                 wall_s=elapsed,worker_cpu_s=finish.ru_utime+finish.ru_stime-cpu.ru_utime-cpu.ru_stime,
                 offered=len(business),offered_bytes=sum(n for i,t,n in business),
                 received=len(times),received_by_cutoff=sum(received.get(i,deadline+1)<=cutoff
                                                          for i,t,size in business),
                 received_bytes_by_cutoff=sum(size for i,t,size in business
                                              if received.get(i,deadline+1)<=cutoff),
                 within_100ms=sum(t<=100_000_000 for t in times),
                 first_receipt_ns=min((received[i] for i,t,n in business if i in received),default=None),
                 supervisor_received=sum(i in received for i,t,f,n in sent if not channel_for(f)),
                 verified_bytes=sum(n for i,t,f,n in sent if i in received))
    if times:
        stats.update(p50_ms=statistics.median(times)/1e6,p95_ms=times[(len(times)*95-1)//100]/1e6,
                     max_ms=times[-1]/1e6)
    with (directory/'bench.json').open('x') as out:
        json.dump(stats,out,indent=2,allow_nan=False)
    print(json.dumps(stats),flush=True)
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name',help='New directory under local-runs/tbwdev22/validation')
    parser.add_argument('test',choices=('load','probe','replay'))
    parser.add_argument('modes',nargs='+')
    parser.add_argument('--case',type=Path)
    args = parser.parse_args()
    if any(Path(n).name!=n or n in ('','..') for n in [args.name,*args.modes]):
        parser.error('Expected simple names')
    base = DEV/'validation'/args.name
    base.mkdir(parents=True)
    seed,session = 58738542,2026300099
    if args.test=='replay':
        if not args.case:
            parser.error('Supply a completed Wi-Fi case')
        data = args.case/'wifi/replay.bin'
        ready = json.loads((args.case.parent/'ready'/f'{args.case.name}.json').read_bytes())
        seed,session = ready['tb_wifi']['seed'],ready['network']['session_id']
    else:
        inputs = loads() if args.test=='load' else probes()
    for mode in args.modes:
        if args.test=='replay':
            run(base/mode,'replay:'+mode,seed,session,replay(data))
        else:
            run(base/mode,mode,seed,session,synthetic(inputs,session))


if __name__=='__main__':
    main()
