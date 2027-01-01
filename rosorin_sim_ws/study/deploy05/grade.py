"""Post-stop deployment audit, one report per directory. No batch selection or pooling."""
import csv
from collections import Counter
import json
from pathlib import Path
import sys

from study.campaign03.grade import audit as campaign_audit
from nav.campaign_arrival import TIMING

HERE=Path(__file__).resolve().parent
CARS=(1,2,3)
MS=1_000_000


def table(path,fields,records):
    with path.open('w',newline='') as stream:
        writer=csv.writer(stream,lineterminator='\n')
        writer.writerow(fields.split())
        writer.writerows(records)


def application_receipts(out,info,trial):
    """Verify the two handoffs and their clocks independently of the radio trace."""
    seen=Counter((key,i,t) for i in range(4) for key,t in
                 json.loads((out/f'app{i}.json').read_text())['seen'])
    with (out/'handoff.jsonl').open() as stream:
        handoff={r[0]:r for r in map(json.loads,stream)}
    matched=True
    missing=[]
    drain=applied=unapplied=0
    with (out/'deliveries.jsonl').open() as stream:
        for key,sent,rx,app,src,dst,kind,seq in map(json.loads,stream):
            item=handoff.pop(key,None)
            if item is None:
                matched=False
                continue
            at=item[3]
            matched &= item==[key,sent,rx,at,src,dst,kind.removeprefix('unapplied_'),seq]
            if kind.startswith('drain_'):
                drain+=1
                matched &= app==at
            elif kind.startswith('unapplied_'):
                unapplied+=1
                matched &= app==at
                if trial['start'] and trial['start']<=at<trial['end']:
                    missing.append(key)
            else:
                applied+=1
                matched &= app>=at and seen[(key,dst,app)]==1
                seen.pop((key,dst,app),None)
    info.update(application_frames=applied,drain_frames=drain,unapplied_frames=unapplied,
                unapplied_window=len(missing))
    return (matched and not handoff and not seen and not missing
            and sorted(missing)==sorted(trial['unapplied']))


def heartbeats(out,info,start,end):
    # The application timestamp is distinct from the earlier ns-3 TCP
    # completion. Final worker drainage never feeds a vehicle's watchdog.
    rows=[]
    prior={}
    with (out/'deliveries.jsonl').open() as stream:
        for line in stream:
            ident,sent,rx,app,src,i,kind,_=json.loads(line)
            if kind!='heartbeat' or src!=0:
                continue
            gap=(app-prior[i])/MS if i in prior else None
            prior[i]=app
            rows.append((i,ident,sent,rx,app,(app-sent)/MS,gap,(app-rx)/MS,
                         start is not None and start<=app<=end))
    table(out/'heartbeat.csv','robot id source_ns tcp_ns application_ns age_ms gap_ms after_tcp_ms autonomous',rows)
    for i in CARS:
        received=[r for r in rows if r[0]==i]
        prefix=f'tb{i}_heartbeat_'
        info[prefix+'frames']=len(received)
        for col,key in ((5,'max_age_ms'),(6,'max_gap_ms'),(7,'max_after_tcp_ms')):
            info[prefix+key]=max((r[col] for r in received if r[col] is not None),default=None)
        info[prefix+'end_age_ms']=(end-received[-1][2])/MS if received else None


def mission(out,info,trial,coverage):
    events=trial['events']
    finish=[e for e in events if e[2]=='finish_evidence']
    recovery={'rescan','rescan_result','early_conflict','early_side','early_unavailable',
              'occupied_goal','retreat','retreat_result','traffic','finish_evidence'}
    table(out/'recovery.csv','ns robot event payload_json',
          ((t,i,k,json.dumps(args,separators=(',',':'))) for t,i,k,*args in events if k in recovery))
    steps=[(e[0],e[0]+e[4],e[4]/MS,e[3]) for e in events if e[2]=='decision']
    table(out/'decisions.csv','slot_ns returned_ns elapsed_ms idle idle_confirmed connected known frontiers candidates choices',
          ((t,end,delay,s['idle'],s.get('idle_confirmed'),s.get('connected'),s['known'],s['frontiers'],
            json.dumps(s['candidates']),json.dumps(s['choices'])) for t,end,delay,s in steps))
    for k in ('early_conflict','early_side','early_unavailable','occupied_goal','rescan','rescan_result'):
        info[k]=sum(e[2]==k for e in events)
    reached={(e[1],e[3]) for e in events if e[2]=='rescan_result' and e[4]=='succeeded'}
    info['rescans_confirmed']=sum(e[2]=='rescan' and (e[1],e[3]) in reached for e in events)
    info['finish_evidence']=finish[-1][3] if finish else None
    info['finish_after_rescan']=finish[-1][4] if finish else None
    info['terminal_status']={k:c['status'] for k,c in trial['cars'].items()}
    info['terminal_faults']={k:c['fault'] for k,c in trial['cars'].items() if c['fault']}
    info['all_terminal']=all(s not in ('active','pending') for s in info['terminal_status'].values())
    info['all_tasks_succeeded']=all(s=='succeeded' for s in info['terminal_status'].values())
    info['idle_confirmed']=sum(bool(row.get('idle_confirmed') and row['idle']) for *_,row in steps)
    info['last_frontiers']=steps[-1][3]['frontiers'] if steps else None
    info['decision_late']=sum(delay>=1000 for _,_,delay,_ in steps)
    info['decision_timely']=bool(steps and not info['decision_late'])
    info['control_timely']=bool(info['cycles'] and not info['missed'] and not info['host_late'])
    table(out/'control.csv','robot report cycles missed host_late max_gap_ns max_work_us',
          ((i,n,*row) for i in CARS if (out/f'tb{i}.log').is_file()
           for n,row in enumerate(TIMING.findall((out/f'tb{i}.log').read_text()),1)))
    info['full_quality']=coverage['full_quality']
    table(out/'coverage.csv','receipt_index receipt_ns robot elapsed_sim_s coverage quality_valid warnings',
          ((r['receipt_index'],r['receipt_ns'],r['robot'],r['elapsed_sim_s'],r['coverage'],
            r['map_quality_valid'],' '.join(r['map_quality_warnings'])) for r in coverage['curve']))
    last=coverage['curve'][-1] if coverage['curve'] else None
    info['terminal_coverage']=last['coverage'] if last and last['map_quality_valid'] else None
    info['terminal_map_age_ms']=max((trial['end']-v)/MS for v in last['source_ns'].values()) if last else None
    info['natural_finish']=trial['reason']=='frontiers_exhausted'
    info['finish_supported']=bool(info['natural_finish'] and info['finish_evidence']=='observed_empty'
            and info['all_tasks_succeeded'] and info['terminal_coverage'] is not None
            and info['terminal_coverage']>=.98 and info['terminal_map_age_ms']<2000)


def audit(out):
    out=Path(out)
    def read(name):
        return json.loads((out/name).read_text())
    host=json.loads((out.parent/(out.name+'.exit')).read_text())
    exits=read('exit.json')
    trial=read('trial.json')
    order=read('order.json')
    expected={'gazebo','observer'}|{f'{k}{i}' for k in ('tb','deskew','gate') for i in CARS}
    if order['sil']:
        expected|={f'{k}{i}' for k in ('hardware','endpoint') for i in range(4)}
    if order['fault']=='restart':
        expected.add('replacement2')
    # Reuse the existing coverage, arrival, native TCP and encounter audits.
    # Keep the same clean-exit rule including SIL's eight extra processes.
    if order['map']=='b':
        from study.deploy05.conflict import audit as conflict_audit
        conflict_audit(out)
    else:
        campaign_audit(out)
    info=read('audit.json')
    if order.get('challenge'):
        info['challenge']=order['challenge']
        info['intro_started']=any(e[2]=='challenge_begin' for e in trial['events'])
        info['intro_closed']=any(e[2]=='challenge_end' for e in trial['events'])
    checks=info['checks']
    checks['clean_exit']=(set(exits)==expected and not any(exits.values())
             and 'Waffle server stop published' in (out/'gazebo.log').read_text()
             and not any('process has died' in (out/f'tb{i}.log').read_text() for i in CARS))
    checks['host_exit']=host['code']==0 and host['name']==out.name
    if order['sil']:
        checks['application_receipts']=application_receipts(out,info,trial)
    info.update(profile=order['profile'],sil=order['sil'],fault=order['fault'],
                host_code=host['code'],expected_processes=len(expected),processes=len(exits),
                missing_processes=sorted(expected-exits.keys()),abnormal_exits={k:v for k,v in exits.items() if v},
                qualified=all(checks.values()),failures=' '.join(k for k,v in checks.items() if not v))
    coverage=read('coverage.json')
    heartbeats(out,info,coverage['start_ns'],trial['end'])
    mission(out,info,trial,coverage)
    if (out/'traffic.json').is_file():
        traffic=read('traffic.json')
        for k in ('moving_encounters','min_gap_m','min_wall_gap_m','mutual_waits','stall_pairs',
                  'waits','resumed','traffic_cancels','confirmed_cancels','reassigned','recovered',
                  'end_waiting','last_report_waiting','last_report_blocked','pending_at_end'):
            info[k]=traffic[k]
    # Engineering qualification stays independent of the task outcome.
    info['strict_complete']=bool(info['qualified'] and info['finish_supported'] and info['full_quality']
        and info['control_timely'] and info['decision_timely'] and info['successes']>0
        and info['within_10cm']==info['successes'])
    (out/'audit.json').write_text(json.dumps(info,allow_nan=False,indent=2)+'\n')
    return info


def main(names):
    for name in names:
        out=HERE/name
        if not all(p.is_file() for p in (HERE/(name+'.exit'),out/'exit.json',out/'trial.json')):
            print(name,'missing host or process closure',flush=True)
            continue
        info=audit(out)
        print(name,{k:info[k] for k in ('reason','qualified','failures','T95_s','T98_s','full_quality',
            'terminal_coverage','control_timely','decision_timely','rescan','rescans_confirmed',
            'finish_evidence','strict_complete')},flush=True)


if __name__=='__main__':
    main(sys.argv[1:])
