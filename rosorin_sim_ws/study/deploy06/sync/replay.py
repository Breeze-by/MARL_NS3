"""Offline socket replay of real captured frames. No ROS graph or robot launch.

Use ./ros.sh python3 -B -m study.deploy06.sync.replay study/deploy05/fix-isolate
The clipped trace starts with fresh TCP connections and does not reproduce
the original pre-window queues or any future robot response.
"""
from collections import defaultdict
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import tempfile
import time

from nav.deploy_wifi import radio
from tools.tb_wifi.pcap import replay
from tools.tb_t98.protocol import HEADER
from study.deploy06.sync import ACK,Fence,TICK


class Captured:
    def __init__(self, source, out):
        self.batch=defaultdict(list)
        self.locations={}
        for target,xyz,batch in replay(source/'wifi/replay.bin'):
            if target & radio.TAIL:
                break
            self.locations[target]=xyz
            for stamp,packet in batch:
                t=(stamp//TICK+1)*TICK
                self.batch[t].append((stamp,packet))
        self.begin=min(min(self.locations),min(self.batch))
        self.end=max(max(self.locations),max(self.batch))
        info=json.loads((source/'wifi/worker.json').read_text())
        radio.ONLINE_EXE=Path(info['argv'][0])
        cfg=info['config']
        cfg['mode']='replay:'+info['argv'][1]
        self.wifi=radio.Radio(cfg['session'],out,cfg,[(0,0,0)]*3)
        self.receipts=[]

    def step(self,t):
        w=self.wifi
        w.anchor(t,time.monotonic_ns())
        if not w.waiting:
            # Keep every original MR3 packet and admission timestamp.
            # Positions are held from the last available mobility sample.
            xyz=self.locations.get(t)
            if xyz is not None:
                self.position=xyz
            batch=self.batch[t]
            parts=[radio.PAIR.pack(t,len(batch)),radio.POSITIONS.pack(*self.position)]
            for stamp,p in batch:
                header=HEADER.unpack_from(p)
                w.received.setdefault((header[2],header[3]),header[8]-1)
                w.in_flight[header[7]]=dict(tx_mr3_sha256=sha256(p).hexdigest(),wifi_admit_ns=stamp)
                parts.extend((radio.PAIR.pack(stamp,len(p)),p))
            w.output=memoryview(b''.join(parts))
            w.target=t
            w.waiting=True
        w.pump(t,False)
        for ident,(meta,_,_) in w.arrivals.items():
            self.receipts.append((ident,meta['wifi_rx_ns'],t))
            yield ident
        w.arrivals.clear()


def run(source):
    out=Path(tempfile.mkdtemp(prefix='trace.',dir=Path(__file__).parent))
    print(out,flush=True)
    os.mkfifo(out/'sync.pipe')
    fd=os.open(out/'sync.pipe',os.O_RDONLY|os.O_NONBLOCK)
    link=Captured(source,out)
    fence=Fence(out)
    link.position=next(iter(link.locations.values()))
    pending=0
    try:
        for t in range(link.begin, link.end+2_000_000_000,TICK):
            list(fence.step(link,t))
            fence.commit(link,t)
            if ACK.unpack(os.read(fd,ACK.size))[0]!=t:
                raise ValueError('radio step not acknowledged')
            pending=max(pending,len(link.wifi.in_flight))
            if t>=link.end and not link.wifi.in_flight:
                break
    finally:
        fence.close()
        os.close(fd)
        link.wifi.close()
    original=[json.loads(line) for line in (source/'handoff.jsonl').read_text().splitlines()]
    ids={HEADER.unpack_from(p)[7] for batch in link.batch.values() for _,p in batch}
    steps=list(csv.DictReader((out/'sync-radio.csv').open()))
    report=dict(source=source.name,begin_ns=link.begin,end_ns=link.end,
        frames=len(ids),received=len(link.receipts),max_in_flight=pending,steps=len(steps),
        original_max_handoff_ms=max((r[3]-r[2])/1e6 for r in original if r[0] in ids and not r[6].startswith('drain_')),
        max_response_ms=max((int(r['completed_host_ns'])-int(r['started_host_ns']))/1e6 for r in steps),
        max_replay_delivery_ms=max((t-rx)/1e6 for _,rx,t in link.receipts),
        clean=link.wifi.clean)
    print(report,flush=True)
    (out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
    if not link.wifi.clean or ids!={r[0] for r in link.receipts} or report['max_replay_delivery_ms']>10:
        raise ValueError('incomplete replay')
    return report


if __name__=='__main__':
    run(Path(sys.argv[1]))
