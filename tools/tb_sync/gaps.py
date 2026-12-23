"""Separate exact-clip sensitivity test with fixed 0.25 RTF.

Anchor the first frame at its fine timestamp. For all other frames, scale
the cumulative host monotonic gap once and round to the nearest ns. No
per-tick normalization, clipping, reordering or extra traffic.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import csv
from io import BytesIO
from pathlib import Path
from statistics import fmean
import sys
from unittest.mock import patch

from . import inputs, report, runner


OUT = runner.OUT/'gaps'
LEFT,RIGHT,TAIL = runner.LEFT,runner.RIGHT,runner.TAIL
KEYS = ('mac_retry_fraction','retries_per_mib','tx_ms','tx_ms_per_mib','tcp_p95_ms')
LOCAL = ('q10','fine','gaps')
PUBLIC = ('q10','q5','q1','fine','gaps')


def original(item):
    """Read the very same clip as runner.trajectory, plus the host times."""
    cache = inputs.CACHE/item['task']
    info = runner.read(cache.with_suffix('.json'))
    if (info['case'],info['session'],info['mode'],info['seed'])!=(
            item['case'],item['session'],item['arm'],item['physics_seed']):
        raise ValueError('Unexpected input cache')
    raw = BytesIO(cache.with_suffix('.bin').read_bytes())
    clip,shifted = [],[]
    for _ in range(info['total_batches']):
        target,count,*xyz = inputs.BATCH.unpack(raw.read(inputs.BATCH.size))
        if target>RIGHT:
            break
        group = []
        for _ in range(count):
            capture,fine,wall,_,_,size = inputs.FRAME.unpack(raw.read(inputs.FRAME.size))
            if target<LEFT or not LEFT<=capture<RIGHT:
                raw.seek(size,1)
                continue
            data = raw.read(size)
            if not shifted:
                first_wall,first_fine = wall,fine
            stamp = first_fine+(wall-first_wall+2)//4
            if stamp>=TAIL or shifted and stamp<shifted[-1][0]:
                raise ValueError('Original gaps are out of order or beyond the common tail')
            group.append((capture,fine,data))
            shifted.append((stamp,capture,fine,data))
        if target>=LEFT:
            clip.append((target,tuple(xyz),group))
    if len(shifted)!=info['clip']['frames']:
        raise ValueError('Incomplete exact clip')
    case = runner.ROOT/'local-runs'/item['task']/item['case']
    return runner.trajectory(case,clip,'clip'),shifted


def shifted_batches(batches,shifted):
    # Reuse fine10's mobility and simulator steps only. Place the input by
    # its new timestamp, even if it crosses its original tick or G26.10.
    cursor = 0
    for end,xyz,_ in runner.project(batches,'fine10',LEFT,RIGHT):
        first = cursor
        while cursor<len(shifted) and shifted[cursor][0]<=end:
            cursor += 1
        yield end,xyz,shifted[first:cursor]
    if cursor!=len(shifted):
        raise ValueError('Missing admission at clip end')


def run(item):
    folder = OUT/item['task']
    if (folder/'run.json').is_file():
        saved = runner.read(folder/'run.json')
        if saved['status']!='verified' or saved['config']!=item['config'] or saved['variant']!='gaps':
            raise ValueError(f'Inspect existing order {folder}')
        return
    batches,shifted = original(item)
    record = dict(task=item['task'],case=item['case'],block=item['block'],arm=item['arm'],
                  scope='clip',variant='gaps',config=item['config'],seed=item['physics_seed'],
                  session=item['session'],worker_mode='replay:'+item['arm'],drain_at_ns=-1,
                  start_ns=LEFT,end_ns=RIGHT,tail_ns=TAIL,step_ns=runner.TICK,
                  first_ns=shifted[0][0],last_ns=shifted[-1][0],rtf=.25)
    # Compute before locally replacing the worker's projection entry.
    projected = list(shifted_batches(batches,shifted))
    folder.mkdir()
    try:
        with patch.object(runner,'project',lambda *_: projected):
            runner.run_worker(folder,record,batches)
        if record['exact_frames']!=len(shifted) or record['delivered']!=len(shifted):
            raise ValueError('Missing exact clip frames')
    except Exception as exc:
        runner.write(folder/'run.json',dict(record,status='failed',error=str(exc)))
        raise
    runner.write(folder/'run.json',dict(record,status='verified'))
    print(item['task'],item['arm'],record['frames'],record['delivered'],flush=True)


def measure(item,variants=LOCAL):
    batches,shifted = original(item)
    packets = report.source_packets(batches,True)
    stamps = {runner.HEADER.unpack_from(body)[7]:t for t,_,_,body in shifted}
    volume = sum(p[5] for p in packets.values() if p[3])
    mib = volume/2**20
    for variant in variants:
        folder = OUT/item['task'] if variant=='gaps' else runner.OUT/'clip'/item['task']/variant
        cfg = runner.read(folder/'run.json')
        if (cfg['config']!=item['config'] or cfg['status']!='verified' or cfg['final_ns']<TAIL
                or cfg['variant']!=variant or cfg['exact_frames']!=len(packets)):
            raise ValueError(f'Mismatched comparison: {folder}')
        arrivals = report.arrivals(folder/'txrx.csv',packets)
        if arrivals.keys()!=packets.keys():
            raise ValueError('Missing native receipt')
        delays = []
        for i,p in packets.items():
            t,_,rx = arrivals[i]
            expected = stamps[i] if variant=='gaps' else p[8 if variant=='q10' else 9]
            if variant in ('q5','q1'):
                quantum = runner.MODES[variant][0]
                expected = expected//quantum*quantum
            if t!=expected:
                raise ValueError(f'Changed admission at {i}')
            if p[3] and rx<TAIL:
                delays.append(rx-t)
        ticks = report.windows(folder/'ticks.csv',{LEFT,TAIL})
        air = report.air(ticks[LEFT],ticks[TAIL])
        yield dict(task=item['task'],arm=item['arm'],block=item['block'],variant=variant,
                   business=cfg['business'],through_tail=len(delays),business_bytes=volume,
                   mac_retry_fraction=air['mac_retries']/air['mac_attempts'],
                   retries_per_mib=air['mac_retries']/mib,tx_ms_per_mib=air['tx_ms']/mib,
                   **air,**report.delay('tcp',delays))


def export(cases,output):
    """Recompute all five timing variants from the existing native logs."""
    counts = ('business','through_tail','business_bytes','mac_attempts','mac_retries')
    means = (*KEYS,'tcp_p50_ms')
    fields = ('level','arm','variant','task','block','n','start_ns','end_ns',*counts,
              'mac_retry_fraction','retries_per_mib','tx_ms','tx_ms_per_mib','tcp_p50_ms','tcp_p95_ms')
    rows = [dict(row,level='run',n=1) for item in cases for row in measure(item,PUBLIC)]
    groups = []
    for arm in dict.fromkeys(r['arm'] for r in rows):
        for variant in PUBLIC:
            subset = [r for r in rows if r['arm']==arm and r['variant']==variant]
            groups.append(dict(level='group',arm=arm,variant=variant,n=len(subset),
                               **{k:sum(r[k] for r in subset) for k in counts},
                               **{k:fmean(r[k] for r in subset) for k in means}))
    with (output.open('x',newline='') if output else nullcontext(sys.stdout)) as stream:
        writer = csv.DictWriter(stream,fieldnames=fields,lineterminator='\n')
        writer.writeheader()
        for row in groups+rows:
            row.update(start_ns=LEFT,end_ns=TAIL)
            writer.writerow({k:round(row[k],9) if isinstance(row.get(k),float) else row.get(k)
                             for k in fields})


def summarize(cases,suffix):
    rows = [row for item in cases for row in measure(item)]
    averages = []
    for arm in dict.fromkeys(r['arm'] for r in rows):
        for variant in LOCAL:
            subset = [r for r in rows if r['arm']==arm and r['variant']==variant]
            averages.append(dict(arm=arm,variant=variant,n=len(subset),
                through_tail=sum(r['through_tail'] for r in subset),
                business=sum(r['business'] for r in subset),
                **{k:fmean(r[k] for r in subset) for k in KEYS}))
    for name,data in [('attempts',rows),('summary',averages)]:
        with (OUT/f'{name}{suffix}.csv').open('x',newline='') as stream:
            writer = csv.DictWriter(stream,fieldnames=list(data[0]),lineterminator='\n')
            writer.writeheader()
            writer.writerows(data)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('check','run','summary','export'))
    parser.add_argument('--output',type=Path,help='Create a new CSV for export. Default is stdout.')
    parser.add_argument('--jobs',type=int,default=2,choices=range(1,5))
    parser.add_argument('--arm',choices=runner.ARMS)
    args = parser.parse_args()
    if args.output and args.action!='export':
        parser.error('--output is only for export')
    plan = runner.read(runner.PLAN)
    if plan['binding']!=runner.binding():
        raise ValueError('Source or worker differs from the frozen replay')
    selected = [r for r in plan['cases'] if not args.arm or args.arm==r['arm']]
    if args.action=='check':
        for item in selected:
            batches,shifted = original(item)
            groups = list(shifted_batches(batches,shifted))
            print(item['task'],len(shifted),sum(len(g) for _,_,g in groups),shifted[-1][0])
    elif args.action=='run':
        OUT.mkdir(exist_ok=True)
        with ProcessPoolExecutor(max_workers=args.jobs) as workers:
            list(workers.map(run,selected))
    elif args.action=='export':
        export(selected,args.output)
    else:
        summarize(selected,'-'+args.arm if args.arm else '')
