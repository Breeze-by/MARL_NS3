"""Single-thread 1x host test on the 18 qualified tbcp25 wireless excerpts.

No ROS, network or robot simulation. Read only the archived native inputs
from G24.95 through each last recorded batch (at most G26.10). Recover each
logical frame outside the timed loop. At the original native admission time
run the sender and receiver back to back, with digest, CRC and byte checks.
Non-grid business messages use the same scheduling thread and integrity path.
The wait includes OS wake-up jitter. Do not infer end-to-end latency or a
hard deadline guarantee. The excerpts precede shared navigation activation.
"""
from collections import defaultdict
from hashlib import sha256
import json
from time import monotonic_ns,thread_time_ns,sleep
import zlib

from tools.tb_compact import codec
from tools.tb_hold.paired import write
from tools.tb_sync.inputs import read
from tools.tb_t98.protocol import HEADER,decode_header
from tools.tb_wifi.pcap import replay
from tools.tb_wifi.design import VALID
from .timing_report import load,stats,ROOT,RESULT,MS,NS,KINDS

START = 24_950_000_000
WORK = ROOT/'local-runs/tblt25host'


def prepare(row):
    """Bind every native excerpt packet to the original receipt and payload in the queue."""
    case = ROOT/'local-runs'/row['task']/row['case']
    frames = json.loads(read(case/'ros-delay-queue.json'))['frames']
    ready = []
    for end,_,batch in replay(case/'wifi/replay.bin'):
        for t,packet in batch:
            h = HEADER.unpack_from(packet)
            channel,src,_,session,flow,i,seq = h[2:9]
            if not channel or t<START:
                continue
            f = frames[i-1]
            logical = codec.decode(packet)
            wire_hash = sha256(packet).digest()
            logical_hash = sha256(logical).digest()
            kind = KINDS[flow%20] if flow in codec.FLOWS else 'other'
            if (i!=f['sequence'] or session!=int(row['session']) or t!=f['wifi_admit_ns']
                    or wire_hash.hex()!=f['tx_mr3_sha256'] or wire_hash.hex()!=f['rx_mr3_sha256']
                    or logical_hash.hex()!=f.get('logical_rx_mr3_sha256',f['rx_mr3_sha256'])
                    or len(logical)!=HEADER.size+f['bytes'] or kind=='shared'):
                raise ValueError(f'{case} #{i}: unexpected replay frame')
            ready.append((t,i,kind,logical,packet,logical_hash,wire_hash,f['mr3_crc32'],session,channel,src,seq))
    ids = [f['sequence'] for f in frames if f['tcp_channel'] and START<=f['wifi_admit_ns']<end]
    if [r[1] for r in ready]!=ids or end>26_100_000_000:
        raise ValueError(f'{case}: incomplete native business excerpt')
    return ready,end


def run(frames):
    records = []
    epoch = monotonic_ns()+10*MS
    for t,i,kind,raw,wire,logical_hash,wire_hash,crc,session,ch,src,seq in frames:
        due = epoch+(t-START)
        remaining = due-monotonic_ns()
        if remaining>0:
            sleep(remaining/NS)
        begin = monotonic_ns()
        cpu = thread_time_ns()
        encoded = codec.encode(raw) if kind!='other' else raw
        if kind!='other' and sha256(raw).digest()!=logical_hash:
            raise ValueError('Changed logical input')
        sent = sha256(encoded).digest()
        decode_header(encoded,session,ch,bool(src),seq)
        actual = sha256(encoded).digest()
        if (actual!=sent or sent!=wire_hash or encoded!=wire or zlib.crc32(encoded)!=crc):
            raise ValueError('Different transmitted bytes')
        restored = codec.decode(encoded) if kind!='other' else encoded
        if restored!=raw or sha256(restored).digest()!=logical_hash:
            raise ValueError('Different logical delivery')
        used = thread_time_ns()-cpu
        finished = monotonic_ns()
        records.append(dict(mr3=i,kind=kind,admit_ns=t,due_ns=due,begin_ns=begin,end_ns=finished,
                            wait_ms=(begin-due)/MS,work_ms=(finished-begin)/MS,cpu_ms=used/MS,
                            latency_ms=(finished-due)/MS))
    return records


def budget(records,end,ms):
    interval = ms*MS
    bins = [0.] * ((end-START)//interval)
    for r in records:
        b = (r['admit_ns']-START)//interval
        if b<len(bins):
            bins[b]+=r['work_ms']
    # The final incomplete bin is excluded only from this service budget,
    # never from per-frame latency.
    return bins


def summary(task,arm,records,intervals):
    result = dict(task=task,arm=arm,frames=len(records))
    for k in (*KINDS.values(),'other'):
        result[k+'_frames']=sum(r['kind']==k for r in records)
    for name,batch in (('all',records),('grid',[r for r in records if r['kind']!='other']),
                       ('mask',[r for r in records if r['kind']=='mask'])):
        for metric in ('wait_ms','work_ms','cpu_ms','latency_ms'):
            for key,v in stats([r[metric] for r in batch]).items():
                if key!='n':
                    result[f'{name}_{metric}_{key}']=v
        for ms in (10,100):
            result[f'{name}_latency_over_{ms}ms']=sum(r['latency_ms']>ms for r in batch)
    for ms,bins in intervals.items():
        result.update({f'step_{ms}ms_n':len(bins),f'step_{ms}ms_max_work_ms':max(bins),
                       f'step_{ms}ms_min_slack_ms':ms-max(bins),
                       f'step_{ms}ms_over_budget':sum(v>ms for v in bins)})
    return result


def main():
    rows = [r for r in load(ROOT/'results/tb-traffic/closed/attempts.csv') if r['outcome'] in VALID]
    WORK.mkdir()
    # Separate disk reads, deserialization and result writing from scheduling.
    prepared = [(r,*prepare(r)) for r in rows]
    completed = [(r,run(f),end) for r,f,end in prepared]
    groups,steps = defaultdict(list),defaultdict(lambda:defaultdict(list))
    results = []
    for r,data,end in completed:
        intervals = {n:budget(data,end,n) for n in (10,100)}
        result = summary(r['task'],r['arm'],data,intervals)
        results.append(dict(result,start_g=START/NS,end_g=end/NS))
        write(WORK/(r['task']+'.csv'),data)
        for arm in (r['arm'],'all'):
            groups[arm].extend(data)
            for n,bins in intervals.items():
                steps[arm][n].extend(bins)
    for arm,records in groups.items():
        results.append(summary('pooled',arm,records,steps[arm]))
    write(RESULT/'host-1x.csv',results)
    print(json.dumps(results[-1],indent=2))


if __name__=='__main__':
    main()
