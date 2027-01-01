"""Offline pilot and fault evidence. Read-only inputs, new outputs here only."""
import json
import math
from pathlib import Path
import sys

from .audit import HERE, MS, measure, records
from study.deploy05.fault_audit import read, rows, receipts, spectrum, car_audit


def durations(values):
    if not values:
        return dict(count=0)
    values=sorted(values)
    return dict(count=len(values),p50_ms=values[(len(values)-1)//2],
                p95_ms=values[math.ceil(.95*len(values))-1],p99_ms=values[math.ceil(.99*len(values))-1],
                max_ms=max(values),over_50ms=sum(v>50 for v in values))


def inspect(out):
    code=read(out.with_suffix('.exit'))['code']
    progress=measure(out)
    trial=read(out/'trial.json')
    a,b=trial['start'],trial['end']
    apps={i:read(out/f'app{i}.json') for i in range(4)}
    events=sorted((e for app in apps.values() for e in app['events']),key=lambda e:e[0])
    ledger=rows(out/'deliveries.jsonl')
    handoff={r[0]:r[3] for r in rows(out/'handoff.jsonl')}
    radio=receipts(out,ledger,apps)
    by_cut=dict(unapplied_in_window=[],application_at_or_after_end=[],native_only_before_end=[],
                drained=[],unapplied_outside=[])
    for idx,sent,rx,app,src,dst,kind,seq in ledger:
        at=handoff[idx]
        if kind.startswith('drain_'):
            by_cut['drained'].append(idx)
        elif kind.startswith('unapplied_'):
            by_cut['unapplied_in_window' if a<=at<b else 'unapplied_outside'].append(idx)
        elif a<=at<b<=app:
            by_cut['application_at_or_after_end'].append(idx)
        if a<=rx<b<=at:
            by_cut['native_only_before_end'].append(idx)
    focus=set().union(*by_cut.values())
    detail=[dict(id=idx,kind=kind,src=src,dst=dst,sent_ns=sent,rx_ns=rx,handoff_ns=handoff[idx],
                 applied_ns=None if kind.startswith(('drain_','unapplied_')) else app)
            for idx,sent,rx,app,src,dst,kind,_ in ledger if idx in focus and handoff[idx]>=a]
    wall={}
    if progress['sync_enabled']:
        radio_rows=[r for r in records(out/'sync-radio.csv') if a<=int(r['clock_ns'])<b]
        p_rows=[r for r in records(out/'sync-physics.csv') if a<=int(r['required_ns'])<b]
        wall=dict(
            service=durations([(int(r['completed_host_ns'])-int(r['started_host_ns']))/MS for r in radio_rows]),
            block=durations([(int(r['after_host_ns'])-int(r['before_host_ns']))/MS for r in p_rows if r['state']=='wait']),
            worst_block=max(p_rows,key=lambda r:int(r['after_host_ns'])-int(r['before_host_ns']),default=None))
    result=dict(code=code,progress=progress,wall=wall,radio=radio,cut=by_cut,details=detail,
                missing_matches_trial=sorted(by_cut['unapplied_in_window'])==sorted(trial['unapplied']))
    if read(out/'order.json')['fault']!='none':
        fault=spectrum(out,events,ledger,trial)
        pose=read(out/'physical.json')
        result.update(exposure=fault,cars={i:car_audit(i,trial,fault,events,ledger,pose,handoff)
                                           for i in range(1,4)})
    return result


if __name__=='__main__':
    for name in sys.argv[1:]:
        out=HERE.parent/name
        data=inspect(out)
        with (HERE/(out.name+'-evidence.json')).open('x') as f:
            json.dump(data,f,indent=2,allow_nan=False)
        print(out.name,data['progress'],data['wall'],{k:len(v) for k,v in data['cut'].items()})
