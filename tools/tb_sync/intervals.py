"""Full-window timing sensitivity, one linear host-to-G scale per session.

Preserve both active endpoints of the fine schedule and scale the cumulative
host gap once, rounded to the nearest nanosecond. All other stamps, payloads
and original mobility steps are fixed. No per-tick constraints or resampling.
"""
import argparse
from bisect import bisect_left
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from io import BytesIO
from pathlib import Path
from statistics import fmean
from unittest.mock import patch

from . import inputs, report, runner


OUT = runner.OUT/'intervals'
OUTPUT = report.OUTPUT/'intervals.csv'
BASE = ('q10','q5','q1','fine')
MODE = 'intervals'
TOTALS = ('offered','offered_bytes','delivered','delivered_in_window','exact_frames','exact_bytes',
          'mac_attempts','mac_retries','mac_drops','tcp_retx','tx_ppdu')
MEANS = ('multi_sender_fraction','mac_retry_fraction','mac_attempts_per_mib','mac_retries_per_mib',
         'tx_ms','tx_ms_per_mib','tx_ppdu_per_mib','tcp_retx_per_mib','tcp_p50_ms','tcp_p95_ms',
         'step_wait_p95_ms','delivery_fraction','in_window_fraction','within_100ms_fraction')


def time_map(item):
    stem = inputs.CACHE/item['task']
    info = runner.read(stem.with_suffix('.json'))
    if (info['case'],info['session'],info['mode'],info['seed'])!=(
            item['case'],item['session'],item['arm'],item['physics_seed']):
        raise ValueError('Wrong cached input')
    data = BytesIO(stem.with_suffix('.bin').read_bytes())
    original = []
    active = []
    for _ in range(info['total_batches']):
        target,n,*xyz = inputs.BATCH.unpack(data.read(inputs.BATCH.size))
        frames = []
        for _ in range(n):
            old,fine,wall,_,_,size = inputs.FRAME.unpack(data.read(inputs.FRAME.size))
            if inputs.START<=old<info['end_ns']:
                active.append((fine,wall))
            frames.append((old,wall,data.read(size)))
        original.append((target,tuple(xyz),frames))
    left,zero = active[0]
    right,final = active[-1]
    numerator,denominator = right-left,final-zero
    if numerator<=0 or denominator<=0 or len(active)!=info['autonomy']['frames']:
        raise ValueError('Invalid active timing endpoints')
    scaling = dict(first_fine_ns=left,last_fine_ns=right,first_host_ns=zero,last_host_ns=final,
                   factor=numerator/denominator,active_frames=len(active),
                   fixed_quarter_end_error_ns=left+(denominator+2)//4-info['end_ns'])
    previous = 0
    batches = []
    for target,xyz,group in original:
        frames = []
        for stamp,wall,body in group:
            mapped = stamp
            if inputs.START<=stamp<info['end_ns']:
                mapped = left+((wall-zero)*numerator+denominator//2)//denominator
                if not inputs.START<=mapped<info['end_ns']:
                    raise ValueError('Active frame crossed a window boundary')
            if mapped<previous:
                raise ValueError('Frame reordering would be required')
            previous = mapped
            frames.append((stamp,mapped,body))
        batches.append((target,xyz,frames))
    return batches,info,scaling


def schedule(batches,variant,start,end):
    """Keep the exact q10 targets and XYZ. Move only active traffic across bins."""
    targets = [t for t,_,_ in batches]
    groups = [[] for _ in targets]
    prior = 0
    for i,(_,_,frames) in enumerate(batches):
        for old,t,packet in frames:
            j = bisect_left(targets,t) if start<=old<end else i
            if j<prior or t>targets[j] or (j and t<targets[j-1]):
                raise ValueError('Invalid batch boundary')
            groups[j].append((t,old,t,packet))
            prior = j
    for (target,xyz,_),group in zip(batches,groups):
        yield target,xyz,group


def verify(folder,batches,record):
    packets = report.source_packets(batches,False)
    previous = runner.OUT/'full'/record['task']
    for mode in BASE:
        directory = previous/mode
        baseline = runner.read(directory/'run.json')
        if (baseline['status']!='verified' or baseline['config']!=record['config']
                or (mode=='q10' and not baseline['baseline_match'])):
            raise ValueError(f'Unverified original input in {directory}')
        # The same per-channel TCP offsets, order, CRC and lengths must be seen
        # in all five versions. The admission times intentionally differ.
        if report.arrivals(directory/'txrx.csv',packets).keys()!=packets.keys():
            raise ValueError(f'Incomplete original receipts in {directory}')
    received = report.arrivals(folder/'txrx.csv',packets)
    if received.keys()!=packets.keys():
        raise ValueError('Incomplete native receipt set')
    mobility = [(target,xyz) for target,xyz,_ in batches]
    # Original q10 step boundaries may have gaps if there was no work.
    targets = report.steps(folder/'steps.csv',mobility,dict(record,variant='q10'))
    if list(targets)[:len(batches)]!=[t for t,_ in mobility]:
        raise ValueError('Changed recorded step targets')
    row = report.measure(folder,record,packets,targets,received)
    row.update(report.radio(folder,record['start_ns'],record['end_ns'],row['offered_bytes']/2**20,False))
    return row


def execute(item):
    folder = OUT/item['task']
    path = folder/'run.json'
    if path.exists():
        saved = runner.read(path)
        if saved['status']!='verified' or saved['config']!=item['config'] or saved['variant']!=MODE:
            raise ValueError(f'Review previous output in {folder}')
        return saved
    batches,info,scale = time_map(item)
    record = dict(task=item['task'],case=item['case'],arm=item['arm'],block=item['block'],
                  config=item['config'],worker_mode=item['arm'],seed=item['physics_seed'],
                  session=item['session'],scope='full',variant=MODE,start_ns=inputs.START,
                  end_ns=info['end_ns'],drain_at_ns=info['drain_at_ns'],quantum_ns=1,
                  step_ns=inputs.TICK,scale=scale)
    folder.mkdir()
    try:
        with patch.object(runner,'project',schedule):
            runner.run_worker(folder,record,batches)
        record['metrics'] = verify(folder,batches,record)
    except Exception as exc:
        runner.write(path,dict(record,status='failed',error=str(exc)))
        raise
    record['status'] = 'verified'
    runner.write(path,record)
    print('verified',item['arm'],item['task'],record['delivered'],round(record['wall_s'],2),flush=True)
    return record


def export(cases):
    with (report.OUTPUT/'attempts.csv').open() as stream:
        base = {(r['task'],r['variant']):r for r in csv.DictReader(stream)
                if r['scope']=='full' and r['variant'] in BASE}
    rows = []
    for case in cases:
        task = case['task']
        result = execute_read(task)
        for mode in (*BASE,MODE):
            other = mode!=MODE
            src = base[task,mode] if other else result['metrics']
            row = dict(level='run',arm=case['arm'],variant=mode,reference='',n=1,block=case['block'],
                       task=task,start_ns=result['start_ns'],end_ns=result['end_ns'])
            if not other:
                row.update(result['scale'])
            row.update({k:int(src[k]) for k in TOTALS})
            row.update({k:float(src[k]) for k in MEANS})
            if any(row[k]!=result['metrics'][k] for k in ('offered','offered_bytes','exact_frames','exact_bytes')):
                raise ValueError(f'Unmatched input totals for {task}')
            rows.append(row)
    groups,pairs = [],[]
    for arm in runner.ARMS:
        lookup = {}
        for mode in (*BASE,MODE):
            selected = [r for r in rows if r['arm']==arm and r['variant']==mode]
            group = dict(level='group',arm=arm,variant=mode,reference='',n=len(selected))
            group.update({k:sum(r[k] for r in selected) for k in TOTALS})
            group.update({k:fmean(r[k] for r in selected) for k in MEANS})
            groups.append(group)
            lookup[mode] = {r['task']:r for r in selected}
        for mode in BASE:
            paired = []
            for task,new in lookup[MODE].items():
                old = lookup[mode][task]
                paired.append(dict(level='pair',arm=arm,variant=MODE,reference=mode,n=1,
                                   task=task,block=new['block'],
                                   **{k:new[k]-old[k] for k in (*TOTALS,*MEANS)}))
            pairs.extend(paired)
            groups.append(dict(level='paired_mean',arm=arm,variant=MODE,reference=mode,n=len(paired),
                               **{k:fmean(r[k] for r in paired) for k in (*TOTALS,*MEANS)}))
    with OUTPUT.open('x',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for r in rows for k in r)),
                                lineterminator='\n')
        writer.writeheader()
        for row in groups+rows+pairs:
            writer.writerow({k:round(v,12) if isinstance(v,float) and k!='factor' else v
                             for k,v in row.items()})


def execute_read(task):
    data = runner.read(OUT/task/'run.json')
    if data['status']!='verified':
        raise ValueError(f'Unverified result for {task}')
    return data


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('run','summary'))
    parser.add_argument('--jobs',type=int,choices=range(1,5),default=4)
    args = parser.parse_args()
    plan = runner.read(runner.PLAN)
    if plan['binding']!=runner.binding():
        raise ValueError('Original worker or replay inputs changed')
    cases = plan['cases']
    if args.action=='run':
        OUT.mkdir(exist_ok=True)
        execute(cases[0])
        for arm in runner.ARMS:
            remaining = [c for c in cases[1:] if c['arm']==arm]
            with ProcessPoolExecutor(max_workers=args.jobs) as pool:
                for job in as_completed([pool.submit(execute,c) for c in remaining]):
                    job.result()
    export(cases)
