"""Audit only finished integrated Gazebo runs. Invoke as a module inside ros.sh."""
from pathlib import Path
from collections import Counter
import csv
import json
import sys

from nav.campaign_score import score
from nav.campaign_arrival import measure
from nav.campaign_traffic import measure as traffic
from nav.pace.report import summarize

HERE=Path(__file__).resolve().parent


def audit(out):
    def read(name):
        return json.loads((out/name).read_text())
    order=read('order.json')
    trial=read('trial.json')
    a=measure(out)
    encounters=traffic(out)
    c=score(out)
    codes=read('exit.json')
    start,end=c['start_ns'],trial['end']
    rows=[json.loads(line) for line in (out/'deliveries.jsonl').read_text().splitlines()]
    wifi=read('wifi/summary.json')
    checks={
        'clean_exit':set(codes)==({'tb1','tb2','tb3','gate1','gate2','gate3','gazebo'} |
                    ({'observer'} if (out/'observer.log').exists() else set()) |
                    ({'deskew1','deskew2','deskew3'} if order.get('deskew') else set()))
            and not any(codes.values()) and 'Waffle server stop published' in (out/'gazebo.log').read_text()
            and not any('process has died' in (out/f'tb{i}.log').read_text() for i in range(1,4)),
        'radio':wifi['frames_in']==wifi['frames_out']==len(rows)
            and read('wifi/exit.json')['clean'] and all(
                any(r[4]==i and r[6]=='map' for r in rows)
                and any(r[5]==i and r[6]=='heartbeat' for r in rows)
                for i in range(1,4)),
        'controllers':a['plugins_verified'] and a['cycles']>0,
        'contacts':all(s['frames']>0 and not s['contacts'] for s in trial['cars'].values()),
        'latched':all(s['drive'] and s['drive'][14] and max(map(abs,s['drive'][5:13]))<.01
                      and s['status'] not in ('pending','active') for s in trial['cars'].values()),
        'window':trial['reason'] in ('budget','frontiers_exhausted','blocked') and
                 not any(s['fault'] for s in trial['cars'].values()) and start is not None,
        'map_quality':bool(c['quality_valid_samples'])}
    if order.get('accelerated'):
        checks['independent_observer']=a['track_source']=='physical.json' and a['track_samples']>0
    if order.get('deskew'):
        # The integrated build has a named correction node and one WMM stream per car.
        def corrected(i):
            lines=(out/f'deskew{i}.log').read_text().splitlines()
            if not lines or not lines[-1].startswith('{'):
                return False
            d=json.loads(lines[-1])
            return (d['node']==f'/tb{i}/ms200_deskew' and d['published']>0
                    and d['max_age_ns']<200_000_000 and d['received']==sum(d[k] for k in
                        ('published','invalid','unbracketed','expired','pending')))
        checks['deskew']=all(corrected(i) for i in (1,2,3))
        with (out/'wifi/txrx.csv').open() as trace:
            native=Counter(tuple(int(r[k]) for k in ('id','rx_ns','src','dst','channel'))
                           for r in csv.DictReader(trace))
        checks['receipts']=native==Counter((i,rx,s,d,s or d) for i,_,rx,_,s,d,_,_ in rows)
        checks['traffic']=encounters.get('ledger_ok',False)
    info=dict(id=out.name,**{k:order[k] for k in ('map','seed','wifi_seed')},
              reason=trial['reason'],qualified=all(checks.values()),
              failures=' '.join(k for k,v in checks.items() if not v),
              T95_s=c['T95_s'],T98_s=c['T98_s'],valid=c['quality_valid_samples'],
              samples=c['samples'],frames=len(rows),**a)
    if start is not None:
        p=summarize(out,dict(start_ns=start,end_ns=end,wall_s=trial['wall_s']))
        # Wall time in trial.json also includes bringup and stop. Only quote
        # timing measured on the corresponding physics interval.
        p.pop('observer_rtf')
        (out/'pace.json').write_text(json.dumps(p,indent=2))
        steps=[e for e in trial['events'] if e[2]=='decision']
        info.update(duration_s=(end-start)/1e9,rtf=p['actual_rtf'],min_1s_rtf=p['min_1s_rtf'],
                    physics_gap_ms=p['max_step_gap_ms'],decisions=len(steps),
                    max_decision_ms=max((e[-1]/1e6 for e in steps),default=None),
                    **{cmd:sum(e[2]=='traffic' and e[-1]==cmd for e in trial['events'])
                       for cmd in ('wait','go','cancel')})
    (out/'audit.json').write_text(json.dumps(dict(checks=checks,**info),indent=2,allow_nan=False))
    return info


def main(names):
    results=[]
    for name in names:
        folder=HERE/name
        if not (folder/'exit.json').exists() or not (folder/'trial.json').exists():
            print(name,'no closed trial')
            continue
        item=audit(folder)
        print(name,{k:item.get(k) for k in ('reason','failures','T95_s','T98_s','successes',
             'settled','within_10cm','max_error_m','rtf','missed','host_late','wait','cancel','retreats')},flush=True)
        results.append(item)
    return results

if __name__=='__main__':
    main(sys.argv[1:])
