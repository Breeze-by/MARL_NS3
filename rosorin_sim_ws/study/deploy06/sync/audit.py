"""Read-only interval audit. CLI saves a new report only under the sync package."""
from bisect import bisect_left
import csv
import json
from pathlib import Path
import sys

from . import TICK

MS=1_000_000
HERE=Path(__file__).resolve().parent


def records(path):
    with path.open() as f:
        yield from csv.DictReader(f)


def measure(out):
    out=Path(out)
    enabled=json.loads((out/'order.json').read_text())['sync']
    fault=out/'sync-failed.txt'
    result=dict(run=out.name,sync_enabled=enabled,sync_verified=False,
                failure=fault.read_text().strip() if fault.exists() else None)
    if not (out/'trial.json').exists():
        result['missing_trial']=True
        return result
    trial=json.loads((out/'trial.json').read_text())
    a,b=trial['start'],trial['end']
    result.update(start_ns=a,end_ns=b,reason=trial['reason'],holds=[
        r for r in trial['events'] if r[2] in ('hold','released','local_trip')],
        trips={k:c['when'] for k,c in trial['cars'].items() if c['fault']})
    if not a or b<=a:
        return result
    expected=list(range(a,b,TICK))
    pace=[(int(v['sim_ns']),int(v['steady_ns'])) for v in records(out/'pace.csv')]
    wall=dict(pace)
    native=[int(r['step_ns']) for r in records(out/'wifi/mobility.csv')
            if r['drain']=='0' and a<=int(r['step_ns'])<b]
    arrivals=[r for r in map(json.loads,(out/'deliveries.jsonl').read_text().splitlines())
              if a<=r[3]<b and not r[6].startswith(('drain_','unapplied_'))]
    result.update(expected_steps=len(expected),native_steps=len(native),
        actual_rtf=(b-a)/(wall[b]-wall[a]) if a in wall and b in wall else None,
        max_native_step_gap_ms=max((y-x for x,y in zip([a]+native,native+[b])),default=0)/MS,
        max_gateway_lag_ms=max(((r[3]-r[2])/MS for r in map(json.loads,(out/'handoff.jsonl').read_text().splitlines())
                                if a<=r[3]<b and not r[6].startswith('drain_')),default=None),
        max_heartbeat_age_ms={str(i):max(((r[3]-r[1])/MS for r in arrivals if r[5]==i and r[6]=='heartbeat'),
                                        default=None) for i in (1,2,3)})
    stall=out/'test-stall.json'
    if stall.exists():
        data=json.loads(stall.read_text())
        t=data['t']
        anchors=[(int(v['sim_ns']),int(v['monotonic_ns'])) for v in records(out/'wifi/anchors.csv')]
        next_tick=next((s for s,_ in anchors if s>t),None)
        # First radio anchor at t is recorded after the injected sleep.
        # Independently bound physical progression at that wall-clock point.
        host=dict(anchors).get(t)
        index=bisect_left([v for _,v in pace],host) if host else 0
        clock=pace[index-1][0] if index else None
        horizon=None
        if host:
            for step in records(out/'physics-steps.csv'):
                if int(step['steady_ns'])>host:
                    break
                horizon=int(step['sim_ns'])
        result['stall']=dict(**data,radio_after_ns=next_tick,last_clock_boundary_ns=clock,
                             physical_at_anchor_ns=horizon,
                             lead_at_anchor_ms=(horizon-t)/MS if horizon else None)
    if not enabled:
        return result
    required=('sync-physics.csv','sync-radio.csv')
    missing=[f for f in required if not (out/f).is_file()]
    if missing:
        result['missing']=missing
        return result
    def window(name,key):
        return [r for r in records(out/name) if a<=int(r[key])<b]
    steps=window('sync-radio.csv','clock_ns')
    fence=window('sync-physics.csv','required_ns')
    times=[int(s['clock_ns']) for s in steps]
    gates=[int(s['required_ns']) for s in fence]
    radio={int(s['clock_ns']):s for s in steps}
    bad=[]
    for f in fence:
        t=int(f['required_ns'])
        s=radio.get(t)
        if (s is None or f['state'] not in ('wait','ready') or int(f['completed_ns'])!=t
                or int(f['world_ns'])!=t+9*MS or int(s['previous_ns'])!=t-TICK
                or not int(s['started_host_ns'])<=int(s['completed_host_ns'])<=int(f['after_host_ns'])
                or not int(f['before_host_ns'])<=int(f['after_host_ns'])
                or t+TICK not in wall or int(f['after_host_ns'])>wall[t+TICK]):
            bad.append(t)
    waits=[(int(f['after_host_ns'])-int(f['before_host_ns']))/MS for f in fence if f['state']=='wait']
    result.update(radio_commits=len(times),physics_checks=len(gates),wait_count=len(waits),
        total_wait_ms=sum(waits),max_wait_ms=max(waits,default=0),bad_steps=bad,
        missing_radio_ns=sorted(set(expected)-set(times)),missing_fences_ns=sorted(set(expected)-set(gates)),
        max_initial_lag_ms=max(((int(f['required_ns'])-int(f['initial_ns']))/MS for f in fence),default=None),
        max_radio_response_ms=max(((int(s['completed_host_ns'])-int(s['started_host_ns']))/MS
                                    for s in steps),default=None),
        max_in_flight=max((int(s['in_flight']) for s in steps),default=None),
        sync_verified=not fault.exists() and not bad and native==expected==times==gates)
    return result


if __name__=='__main__':
    for name in sys.argv[1:]:
        data=measure(Path(name))
        with (HERE/(data['run']+'.json')).open('x') as f:
            json.dump(data,f,indent=2,allow_nan=False)
        print(data)
