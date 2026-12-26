"""Fixed-input ns-3 replay. No ROS, motion feedback or safety interventions."""
from bisect import bisect_left
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from multiprocessing import get_context
import sys
import struct

from tools.tb_sync.inputs import ARRIVAL, QUEUE, read
from tools.tb_t98.protocol import HEADER, MAGIC, VERSION
from . import calibrate
from .pcap import replay
from .radio import ONLINE_EXE, ROOT

NS = 10**9
START, END = 20*NS, 30*NS
OUT = ROOT/'local-runs/tbthreshold23'
OUTPUT = ROOT/'results/tb-wifi/threshold.csv'
TASKS = ('tbwi2301','tbwf23x3')
MODES = ['good',*(f'attenuation:{db}' for db in (16,18,20,22,24,28)),
         *(f'load:{rate}' for rate in (120,180,240,320))]


def prepare(task,end=END):
    order = ROOT/'local-runs'/task
    slot, = json.loads((order/'plan.json').read_bytes())['slots']
    case = order/slot['identity']
    captured = {}
    for match in QUEUE.finditer(read(case/'ros-delay-queue.json')):
        ident,_,_,t = map(int,match.groups())
        if t>=end:
            break
        captured[ident] = t
    packets = {HEADER.unpack_from(p)[7]:(t,p)
               for _,_,batch in replay(case/'wifi/replay.bin') for t,p in batch}
    headers = {}
    for match in ARRIVAL.finditer(read(case/'network-gateway.json')):
        raw,rpc = match.groups()
        meta = json.loads(raw)
        i = meta['native_id']
        if i not in captured:
            continue
        headers[i] = HEADER.pack(MAGIC,VERSION,meta['tcp_channel'],meta['sender'],
            meta['receiver'],meta['session_id'],meta['flow'],i,meta['tcp_sequence'],
            int(rpc),meta['endpoint_capture_monotonic_ns'],meta['source_stamp_ns'],
            meta['tcp_bytes']-HEADER.size)
        if len(headers)==len(captured):
            break
    batches = []
    i = 0
    with (case/'wifi/mobility.csv').open() as stream:
        for row in csv.DictReader(stream):
            step = int(row['step_ns'])
            xyz = tuple(float(row[f'tb{j}_{k}']) for j in (1,2,3) for k in 'xyz')
            batch = []
            for _ in range(int(row['frames'])):
                i += 1
                stamp,head = captured[i],headers[i]
                if i in packets:
                    t,body = packets[i]
                    if t!=stamp or body[:HEADER.size]!=head:
                        raise ValueError(f'Original MR3 mismatch {task} {i}')
                else:
                    body = head+bytes(HEADER.unpack(head)[-1])
                batch.append((stamp,body))
            batches.append((step,xyz,batch))
            if step>=end:
                break
    if step!=end or i!=len(captured):
        raise ValueError('Incomplete replay schedule')
    return slot,batches


def execute(mode):
    calibrate.WORKER = ONLINE_EXE
    directory = base/mode
    try:
        return calibrate.run(directory,'replay:'+mode,slot['physics_seed'],slot['session'],batches)
    except (struct.error, BrokenPipeError):
        # A native TCP shutdown terminates the worker before the next step header.
        if 'TCP closed unexpectedly' not in (directory/'worker.log').read_text():
            raise
        print(task,mode,'early TCP shutdown',flush=True)


EXTRA = {'tbwi2301':['attenuation:17','attenuation:17.5'],
         'tbwf23x3':['attenuation:23','attenuation:23.5']}


def age(events,steps,limit):
    """Age of most recent available MR3 source at each observed R92 step."""
    first = None
    maximum = 0
    last = None
    for step in steps:
        if step in events:
            last = events[step]
        if step>=START:
            if last is None or last>step:
                raise ValueError(f'Missing or future source at {step}')
            gap = step-last
            maximum = max(maximum,gap)
            if gap>limit and first is None:
                first = step/NS
    return first,maximum/NS


def result(task,mode,slot,batches,*,directory=None,recovery=None,end=END):
    if directory is None:
        directory = OUT/task/mode
    summary = json.loads((directory/'summary.json').read_bytes())
    if (summary['offset_ns']!=3*NS or summary['mode']!='replay:'+mode
            or summary['seed']!=slot['physics_seed'] or summary['session']!=slot['session']):
        raise ValueError(f'Worker profile mismatch {directory}')
    final = summary['final_ns']
    steps = [step for step,_,_ in batches if step<=final]
    cutoff = steps[-1]
    error = (directory/'worker.log').read_text().strip()
    if cutoff<end and not error:
        raise ValueError(f'Truncated replay {directory}')
    with (directory/'txrx.csv').open() as stream:
        received = {int(r['id']):(int(r['capture_ns']),int(r['rx_ns'])) for r in csv.DictReader(stream)}
    if len(received)!=summary['frames_out']:
        raise ValueError(f'Incomplete native ledger {directory}')
    status = 'worker_error' if error else ('complete' if summary['clean'] else 'pending_at_limit')
    row = dict(task=task,case=slot['identity'],seed=slot['physics_seed'],mode=mode,
               status=status,worker_error=error,final_g=final/NS,cutoff_g=cutoff/NS)
    events = {f:{} for f in (21,41,61,30,50,70)}
    latest = [0]*4
    offered = delivered = released = missing = exact = 0
    goals = {f:[] for f in (220,240,260)}
    for step,_,batch in batches:
        if step>cutoff:
            break
        for t,packet in batch:
            fields = HEADER.unpack_from(packet)
            ch,flow,i,source = fields[2],fields[6],fields[7],fields[11]
            if not ch:
                continue
            stamp,rx = received.get(i,(t,end+4*NS))
            if stamp!=t:
                raise ValueError(f'Admission mismatch {i}')
            ready = steps[bisect_left(steps,rx)] if rx<=cutoff else end+1
            latest[ch] = max(latest[ch],ready)
            release = latest[ch]
            if flow in events and release<=cutoff:
                events[flow][release] = source
            if t<START:
                continue
            offered += 1
            delivered += rx<=cutoff
            released += release<=cutoff
            missing += i not in received
            exact += 24_950_000_000<=step<=26_100_000_000
            if flow in goals:
                goals[flow].append((rx-t if rx<=cutoff else None,release-t if release<=cutoff else None))
    row.update(offered=offered,exact_frames=exact,tcp_received=delivered,
               tcp_fraction=delivered/offered,not_received_at_cutoff=offered-delivered,
               not_received_by_final=missing,fifo_released=released)
    for flow,history in events.items():
        is_mask = flow in (30,50,70)
        key = ('mask' if is_mask else 'map')+str(flow)
        first,maximum = age(history,steps,800_000_000 if is_mask else 4*NS)
        row[key+'_first_over_g'] = first
        row[key+'_max_age_s'] = maximum
        if recovery is not None and is_mask:
            # First batch with a mask generated at or after RF recovery.
            fresh = next((step for step,stamp in history.items()
                          if stamp>=recovery and step-stamp<=800_000_000),None)
            row[key+'_post_recovery_wait_s'] = (fresh-recovery)/NS if fresh else None
    for f,values in goals.items():
        row[f'goal{f}_n'] = len(values)
        row[f'goal{f}_unreleased'] = sum(v[1] is None for v in values)
        for idx,label in enumerate(('tcp','fifo')):
            delays = [v[idx]/NS for v in values if v[idx] is not None]
            row[f'goal{f}_{label}_max_s'] = max(delays,default=None)
    return row


# Keep the robot trace fixed, changing only the Wi-Fi random seed.
SENSITIVITY = {TASKS[0]:['attenuation:17.5','attenuation:18'],
               TASKS[1]:['attenuation:23','attenuation:23.5','load:240','load:320']}


if __name__=='__main__':
    action = sys.argv[1]
    if action not in ('run','boundary','seeds','summary','seed-summary','full','full-summary'):
        raise ValueError('Expected run, boundary, seeds, full, summary, seed-summary or full-summary')
    alternate = action in ('seeds','seed-summary')
    full = action in ('full','full-summary')
    rows = []
    for task in sys.argv[2:] or (TASKS[1:] if full else TASKS):
        if task not in TASKS:
            raise ValueError(task)
        end = END
        if full:
            # Match the original qualified x3 trajectory through its T98 receipt.
            p = ROOT/'local-runs'/task/'x3f1a2/t98-online.json'
            end = json.loads(p.read_bytes())['bound_sim_ns']
        source,batches = prepare(task,end)
        for offset in ((1,2) if alternate else (0,)):
            slot = dict(source,physics_seed=source['physics_seed']+offset)
            base = OUT/task
            if alternate:
                base = base/f"seed-{slot['physics_seed']}"
            modes = SENSITIVITY[task] if alternate else MODES+EXTRA[task]
            if full:
                base = base/'full'
                modes = ['attenuation:20','attenuation:21','attenuation:22','attenuation:23']
            if action.endswith('summary'):
                for setting in modes:
                    rows.append(result(task,setting,slot,batches,directory=base/setting,end=end))
            else:
                if not alternate and not full:
                    modes = MODES if action=='run' else EXTRA[task]
                with ProcessPoolExecutor(max_workers=4 if full else 2,mp_context=get_context('fork')) as pool:
                    list(pool.map(execute,modes))
    if rows:
        output = OUTPUT.with_name('threshold-seeds.csv') if alternate else OUTPUT
        if full:
            output = OUTPUT.with_name('threshold-full.csv')
        with output.open('w') as out:
            writer = csv.DictWriter(out,fieldnames=list(rows[0]),lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
