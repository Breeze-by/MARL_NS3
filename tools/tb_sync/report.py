"""Read completed ns-3 replays and compare timings within each recorded input.

One source session contributes one observation, including in paired contrasts.
The measurement cohort is selected by original capture time, never by receipt.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import fmean
from tempfile import TemporaryDirectory
import zlib

from tools.tb_t98.protocol import HEADER


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT / 'local-runs/tbsync22'
OUTPUT = ROOT / 'results/tb-sync'
MS = 1_000_000
TICK = 10 * MS
TRACE = 24_950 * MS
TAIL = 26_500 * MS


def read(path):
    return json.loads(path.read_bytes())


def source_packets(batches, clip):
    """Reconstruct the expected stream offsets independently of segmentation."""
    offsets = defaultdict(lambda: 1)
    packets = {}
    zeros = memoryview(bytes(4 * 1024**2))
    for _, _, batch in batches:
        for capture, fine, packet in batch:
            if clip and not TRACE <= capture < 26_100 * MS:
                continue
            _, _, channel, src, dst, _, flow, ident, seq, *_, body = HEADER.unpack_from(packet)
            size = HEADER.size + body
            crc = zlib.crc32(packet)
            exact = len(packet) == size
            if not exact:
                if len(packet) != HEADER.size:
                    raise ValueError('Partial MR3 body in source')
                crc = zlib.crc32(zeros[:body], crc)
            key = channel, src
            packets[ident] = (flow, src, dst, channel, seq, size, offsets[key], crc,
                              capture, fine, 'exact' if exact else 'length')
            offsets[key] += size
    if list(packets) != list(range(min(packets), max(packets)+1)):
        raise ValueError('Nonconsecutive source frame IDs')
    return packets


def windows(path, boundaries):
    """Cumulative native counters are snapshots of [G20, end_ns)."""
    selected = defaultdict(dict)
    with path.open() as stream:
        for row in csv.DictReader(stream):
            t = int(row['end_ns'])
            if t in boundaries:
                selected[t][int(row['node'])] = row
    if 20_000 * MS in boundaries:
        selected[20_000 * MS] = {i: Counter() for i in range(5)}
    if set(selected) != set(boundaries) or any(set(x) != set(range(5)) for x in selected.values()):
        raise ValueError(f'Missing tick boundary in {path}')
    return selected


def air(before, after):
    def delta(k, nodes=range(4)):
        return sum(int(after[n][k]) - int(before[n][k]) for n in nodes)
    return dict(mac_attempts=delta('data_mpdu'), mac_retries=delta('retries'),
                mac_drops=delta('mac_drop'), tcp_retx=delta('tcp_retx'),
                tx_ppdu=delta('tx_ppdu'), tx_ms=delta('tx_air_ns') / MS,
                background_ms=delta('tx_air_ns', [4]), background_sent=delta('udp_sent', [4]))


def trace_counts(path):
    """Separate data segments from pure TCP ACKs in the full capture interval."""
    c = Counter()
    with path.open('rb') as stream:
        for line in stream:
            if b',PhyTxPsduBegin,' not in line and b',TcpTx,' not in line:
                continue
            r = line.split(b',')
            if r[3] == b'4' or not TRACE <= int(r[1]) < TAIL:
                continue
            if r[2] == b'TcpTx':
                if int(r[8]) not in (21000, 22000) and int(r[12]) > 0:
                    c['tcp_segments'] += 1
                    c['tcp_bytes'] += int(r[12])
            elif r[29].startswith(b'QOSDATA'):
                retry = int(r[17])
                c['attempts'] += 1
                c['retries'] += retry
                c['first_aggregated'] += not retry and int(r[21]) > 1
                if int(r[12]) > 0:
                    c['payload_retries'] += retry
                    c['payload_first'] += not retry
    return c


def radio(directory, start, end, mib, clip):
    stop = end // TICK * TICK
    ticks = windows(directory/'ticks.csv', {start, stop, TAIL} if clip else {start, stop})
    main = air(ticks[start], ticks[stop])
    # With clip inputs there is no new business in the fixed 400 ms tail.
    # The full replay continues to send next-window frames, so do not add a tail.
    out = dict(radio_end_ns=stop, **main,
               mac_retry_fraction=main['mac_retries']/main['mac_attempts'],
               mac_first=main['mac_attempts'] - main['mac_retries'])
    for k in ('mac_attempts','mac_retries','tx_ms','tx_ppdu','tcp_retx'):
        out[k+'_per_mib'] = main[k] / mib
    if clip:
        stats = air(ticks[start], ticks[TAIL])
        c = trace_counts(directory/'trace.csv')
        if (c['attempts'], c['retries']) != (stats['mac_attempts'], stats['mac_retries']):
            raise ValueError(f'MAC trace and radio counters disagree in {directory}')
        first = c['attempts'] - c['retries']
        out.update(through_tail_retries_per_mib=c['retries']/mib,
                   through_tail_tx_ms_per_mib=stats['tx_ms']/mib,
                   through_tail_tcp_segments_per_mib=c['tcp_segments']/mib,
                   through_tail_segment_mean_bytes=c['tcp_bytes']/c['tcp_segments'],
                   through_tail_first_aggregated_fraction=c['first_aggregated']/first,
                   through_tail_payload_retries_per_mib=c['payload_retries']/mib,
                   through_tail_tcp_ack_retries_per_mib=(c['retries']-c['payload_retries'])/mib,
                   through_tail_payload_first_per_mib=c['payload_first']/mib)
    return out


def steps(path, mobility, config):
    """Every new substep must retain the corresponding original 3-D positions."""
    targets = {}
    i = 0
    previous = 0
    with path.open() as f:
        rows = csv.reader(f)
        next(rows)
        for t, drain, count, *coords in rows:
            t = int(t)
            while i+1 < len(mobility) and mobility[i][0] < t:
                i += 1
            if (t <= previous or tuple(map(float, coords)) != mobility[i][1]
                    or bool(int(drain)) != (0 <= config['drain_at_ns'] <= previous)
                    or (previous < config['end_ns'] and t > config['start_ns']
                        and config['variant'] != 'q10' and t-previous > config['step_ns'])):
                raise ValueError(f'Unexpected mobility or substep at {t} in {path}')
            targets[t] = int(count)
            previous = t
    if previous != config['final_ns'] or any(t not in targets for t, _ in mobility if t <= previous):
        raise ValueError(f'Missing original clock boundary in {path}')
    return targets


def arrivals(path, packets):
    # TCP stream segmentation may vary, but the start byte of each MR3 frame may not.
    received = {}
    next_offset = defaultdict(lambda: 1)
    with path.open() as f:
        rows = csv.reader(f)
        next(rows)
        for row in rows:
            ident, flow, src, dst, channel, seq, size, t, write, rx, offset, crc = map(int, row)
            if (ident in received or offset != next_offset[channel, src]
                    or (flow, src, dst, channel, seq, size, offset, crc) != packets[ident][:8]
                    or not t <= write <= rx):
                raise ValueError(f'Unexpected TCP frame {ident} in {path}')
            next_offset[channel, src] += size
            received[ident] = t, write, rx
    return received


def delay(name, values):
    values.sort()
    n = len(values)
    if not n:
        return {f'{name}_p50_ms': None, f'{name}_p95_ms': None}
    return {f'{name}_p{p}_ms': values[(p*n-1)//100] / MS for p in (50, 95)}


def measure(directory, config, packets, targets, received):
    start, end, quantum = (config[k] for k in ('start_ns','end_ns','quantum_ns'))
    delivery = []
    callback = []
    transmitters = defaultdict(set)
    bursts = Counter()
    seen = set()
    offered = nbytes = exact = exact_bytes = within = within_100 = 0
    with (directory/'admission.csv').open() as f:
        rows = csv.reader(f)
        next(rows)
        for row in rows:
            fid, flow, original, fine, admit, size, crc, source, submit, returned, rx = row
            ident = int(fid)
            f0, src, _, channel, _, length, _, check, t, sub, kind = packets[ident]
            in_window = start <= t < end
            if not in_window:
                sub = t
            projected = sub//quantum*quantum if in_window and quantum < TICK else t
            if (ident in seen or (int(flow), int(original), int(fine), int(admit), int(size), int(crc), source)
                    != (f0, t, sub, projected, length, check, kind)):
                raise ValueError(f'Unexpected timing or bytes for {ident} in {directory}')
            seen.add(ident)
            targets[int(submit)] -= 1
            arrival = received.get(ident)
            if arrival:
                capture, write, read_ns = arrival
                if (capture != projected or int(rx) != read_ns or int(returned) not in targets
                        or not read_ns <= int(returned)):
                    raise ValueError(f'Native receipt disagrees for {ident} in {directory}')
            if not in_window or not channel:
                continue
            offered += 1
            nbytes += length
            bursts[projected] += 1
            transmitters[projected].add(src)
            if kind == 'exact':
                exact += 1
                exact_bytes += length
            if arrival:
                delivery.append(read_ns-projected)
                callback.append(int(returned)-read_ns)
                within += read_ns < end
                within_100 += read_ns-projected <= 100*MS
    if len(seen) != len(packets) or any(targets.values()):
        raise ValueError(f'Submitted batch sizes do not match the input in {directory}')
    simultaneous = sum(bursts[t] for t, nodes in transmitters.items() if len(nodes) > 1)
    return dict(offered=offered, offered_bytes=nbytes, exact_frames=exact, exact_bytes=exact_bytes,
                distinct_times=len(bursts), multi_sender_fraction=simultaneous/offered,
                delivered_in_window=within, delivered=len(delivery),
                delivery_fraction=len(delivery)/offered, in_window_fraction=within/offered,
                within_100ms_fraction=within_100/offered,
                **delay('tcp', delivery), **delay('step_wait', callback))


def check_baseline(case, received, row):
    """The full q10 replica must reproduce original writes, arrivals and air counts."""
    with (case/'wifi/txrx.csv').open() as data:
        original = csv.reader(data)
        next(original)
        n = 0
        for r in original:
            if received[int(r[0])] != tuple(map(int, r[7:10])):
                raise ValueError(f'Original TCP timing mismatch in {case} at MR3 {r[0]}')
            n += 1
    t, u = row['start_ns'], row['radio_end_ns']
    prior = windows(case/'wifi/ticks.csv', {t,u})
    if len(received) != n or any(row[k] != v for k,v in air(prior[t], prior[u]).items()):
        raise ValueError(f'Original frame count or active radio counters differ in {case}')


def cohort(plan, order, scope, variants):
    from . import inputs

    clip = scope == 'clip'
    case = ROOT/'local-runs'/order['task']/order['case']
    batches, diagnostics = inputs.load(case, full=not clip)
    packets = source_packets(batches, clip)
    del batches
    with (case/'wifi/mobility.csv').open() as stream:
        original = csv.reader(stream)
        next(original)
        mobility = [(int(r[0]),tuple(map(float,r[4:]))) for r in original]
    if clip:
        limits = plan['clip_window_ns']
    else:
        audit = read(case.parent/'audit'/f'{case.name}.json')
        limits = [round(audit['actual_window'][k]*10**9) for k in ('start','end')]

    timed = [i for i,p in packets.items() if p[3] and limits[0] <= p[8] < limits[1]]
    clock_controls = {}
    for v in variants:
        directory = STUDY/scope/order['task']/v
        meta = read(directory/'run.json')
        native = read(directory/'summary.json')
        config = order['config']
        worker = ('replay:' if clip else '') + order['arm']
        if (meta['status'] != 'verified' or meta['variant'] != v or meta['scope'] != scope
                or meta['case_relative'] != str(case.relative_to(ROOT))
                or meta['input_diagnostics'] != diagnostics
                or [meta['start_ns'],meta['end_ns']] != limits
                or [meta['quantum_ns'],meta['step_ns']] != plan['modes'][v]
                or meta['config'] != config
                or (native['mode'], native['seed'], native['session']) != (worker, diagnostics['seed'], diagnostics['session'])
                or (not clip and v == 'q10' and not meta['baseline_match'])
                or any(native[k] != config[k] for k in ('session','seed','mcs','power_dbm','load_mbps','loss_db','offset_ns'))
                or native['final_ns'] != meta['final_ns']):
            raise ValueError(f'Run metadata differs from plan in {directory}')
        targets = steps(directory/'steps.csv', mobility, meta)
        received = arrivals(directory/'txrx.csv', packets)
        if (not native['clean'] or native['frames_in'] != len(packets)
                or native['frames_out'] != len(received) or len(packets) != len(received)
                or native['bytes_out'] != native['bytes_in']
                or native['bytes_in'] != sum(p[5] for p in packets.values())):
            raise ValueError(f'Incomplete replay in {directory}')
        row = dict(scope=scope,task=order['task'],block=order['block'],arm=order['arm'],
                   variant=v, session=config['session'],seed=config['seed'],
                   start_ns=limits[0],end_ns=limits[1],quantum_ns=meta['quantum_ns'],
                   step_ns=meta['step_ns'],final_ns=meta['final_ns'],
                   all_frames=len(packets),all_bytes=native['bytes_in'],
                   **measure(directory,meta,packets,targets,received))
        row.update(radio(directory, *limits, row['offered_bytes']/1024**2, clip))
        if v == 'q10' and not clip:
            check_baseline(case, received, row)
        # For matched timing controls check every receipt timestamp, not just P95.
        if v in ('fixed1','fixed5','fine10','fine','q10'):
            rx = [received[i][2] for i in timed]
            control = clock_controls.setdefault(meta['quantum_ns'], (v,rx))
            row['clock_control'] = control[0]
            row['changed_receipts'] = sum(x != y for x,y in zip(control[1],rx,strict=True))
        if clip:
            row['after_tail'] = sum(received[i][2] >= TAIL for i in timed)
        yield row


METRICS = (
    'multi_sender_fraction', 'mac_retry_fraction', 'mac_attempts_per_mib',
    'mac_retries_per_mib', 'tx_ms_per_mib', 'tx_ppdu_per_mib', 'tcp_retx_per_mib',
    'tcp_p50_ms', 'tcp_p95_ms', 'step_wait_p95_ms',
    'delivery_fraction', 'in_window_fraction', 'within_100ms_fraction',
    'through_tail_retries_per_mib', 'through_tail_tx_ms_per_mib',
    'through_tail_tcp_segments_per_mib', 'through_tail_segment_mean_bytes',
    'through_tail_first_aggregated_fraction', 'through_tail_payload_first_per_mib',
    'through_tail_payload_retries_per_mib', 'through_tail_tcp_ack_retries_per_mib',
)


def summarize(rows):
    """Each mean weights independent source sessions equally, not their frames."""
    groups = defaultdict(list)
    for r in rows:
        groups[r['scope'],r['arm'],r['variant']].append(r)
    for (scope,arm,v), records in groups.items():
        totals = {k:sum(r[k] for r in records) for k in (
            'offered','offered_bytes','delivered','delivered_in_window','exact_frames','exact_bytes',
            'mac_attempts','mac_retries','mac_drops','tcp_retx','changed_receipts','after_tail')
            if k in records[0]}
        means = {k:fmean(r[k] for r in records) for k in METRICS if k in records[0]}
        yield dict(scope=scope,arm=arm,variant=v,n=len(records),**totals,**means)


def contrast(rows):
    groups = defaultdict(lambda: defaultdict(dict))
    for r in rows:
        groups[r['scope'],r['arm']][r['variant']][r['task']] = r
    for (scope,arm), variants in groups.items():
        pairs = [(v,'q10') for v in variants if v != 'q10']
        pairs += [('q5','fixed5'),('q1','fixed1'),('fine','fixed1'),('fine','fine10')]
        for v, ref in pairs:
            if v not in variants or ref not in variants:
                continue
            if variants[v].keys() != variants[ref].keys():
                raise ValueError('Unpaired study rows')
            for key in METRICS:
                if key not in next(iter(variants[v].values())):
                    continue
                delta = [r[key]-variants[ref][task][key] for task,r in variants[v].items()]
                yield dict(scope=scope,arm=arm,variant=v,control=ref,metric=key,n=len(delta),
                           mean_delta=fmean(delta),min_delta=min(delta),max_delta=max(delta),
                           lower=sum(x<0 for x in delta),equal=delta.count(0),higher=sum(x>0 for x in delta))


def write(path, rows):
    columns = list(dict.fromkeys(k for row in rows for k in row))
    with path.open('x',newline='') as file:
        output = csv.DictWriter(file,fieldnames=columns)
        output.writeheader()
        for row in rows:
            output.writerow({k: round(v,9) if isinstance(v,float) else v for k,v in row.items()})


def export(directory, plan, rows):
    # Wait for whole paired sets. Use plan order even when audits finish out of order.
    index = {(r['scope'],r['task'],r['variant']):r for r in rows}
    ordered = [index[scope,case['task'],v] for scope,variants in plan['variants'].items()
               for case in plan['cases'] for v in variants]
    if len(index) != len(rows) or len(ordered) != len(rows):
        raise ValueError('Incomplete or duplicated study records')
    if directory.exists():
        raise FileExistsError(f'Choose a new --output directory to preserve {directory}')
    directory.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=directory.parent,prefix='.tb-sync-') as stage:
        dest = Path(stage)
        write(dest/'attempts.csv', ordered)
        write(dest/'summary.csv', list(summarize(ordered)))
        write(dest/'pairs.csv', list(contrast(ordered)))
        dest.chmod(0o755)
        dest.rename(directory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true',help='Create tables under results/tb-sync')
    parser.add_argument('--output',type=Path,default=OUTPUT)
    parser.add_argument('--scope',choices=('clip','full'))
    parser.add_argument('--arm',choices=('good','poor','weak'))
    args = parser.parse_args()
    if args.write and (args.scope or args.arm):
        parser.error('Select the entire replay cohort to produce tables')
    plan = read(STUDY/'plan.json')
    rows = []
    for scope, variants in plan['variants'].items():
        if args.scope and scope != args.scope:
            continue
        for order in plan['cases']:
            if args.arm and args.arm != order['arm']:
                continue
            rows.extend(cohort(plan,order,scope,variants))
    results = list(summarize(rows))
    for r in results:
        print(r['scope'], r['arm'], r['variant'], r['n'],
              f"retry={r['mac_retry_fraction']:.2%} per_MiB={r['mac_retries_per_mib']:.2f}",
              f"tx_ms/MiB={r['tx_ms_per_mib']:.2f} P95_ms={r['tcp_p95_ms']:.3f}")
    if args.write:
        export(args.output,plan,rows)


if __name__ == '__main__':
    main()
