"""Grade closed runs with the deployment 05 criteria plus independent 06 evidence."""
import csv
import json
from math import dist
from pathlib import Path
import re
import sys

from study.deploy05.validate_sil import read,validate
from study.deploy06.sync.audit import measure

HERE=Path(__file__).resolve().parent


def stop_evidence(trial):
    decisions=[e for e in trial['events'] if e[2]=='decision'][-6:]
    if len(decisions)<6 or trial['reason']!='frontiers_exhausted':
        return False
    rows=[e[3] for e in decisions]
    first=rows[0]
    return (decisions[-1][0]-decisions[0][0]>=5_000_000_000
            and max(r['known'] for r in rows)-min(r['known'] for r in rows)<=8
            and all(r['idle'] and r['idle_confirmed'] and r['connected'] and not r['frontiers']
                    and not any(r['candidates']) and len(r['stages'])==3
                    and all(v['free_visited']>1 for v in r['stages'].values())
                    and all(dist(p,q)<=.05 for p,q in zip(first['stationary_poses'],r['stationary_poses']))
                    for r in rows)
            and all(b>a for a,b in zip(first['map_stamps'],rows[-1]['map_stamps']))
            and all(c['status']=='succeeded' and not c['fault'] for c in trial['cars'].values()))


def grade(host,records):
    out=HERE/host['name']
    row=validate(host,records,HERE)
    row.update(strict06=False,sync_verified=False)
    if 'checks' not in row:
        return row
    order,trial=read(out/'order.json'),read(out/'trial.json')
    sync=measure(out)
    (out/'timing.json').write_text(json.dumps(sync,indent=2,allow_nan=False)+'\n')
    for k in ('sync_verified','native_steps','expected_steps','physics_checks','radio_commits',
              'max_gateway_lag_ms','max_wait_ms','total_wait_ms','wait_count','actual_rtf','max_heartbeat_age_ms'):
        row[k]=sync.get(k)
    logs=[(out/f'tb{i}.log').read_text() for i in (1,2,3)]
    snapshots=[[dict(re.findall(r'(\w+)=(\d+)',line)) for line in log.splitlines()
                if 'ROSOrinSnapshot06 scans=' in line] for log in logs]
    row['snapshot_maps']=list(map(len,snapshots))
    for k in ('capture_us','scan_wait_us','scan_work_us','raster_us'):
        row['max_'+k]=max((int(r[k]) for car in snapshots for r in car),default=None)
    row['snapshot_verified']=order['snapshot'] and all(snapshots)
    row['local40_verified']=order['local_hz']==40 and all('local_costmap update_frequency=40.0' in log for log in logs)
    row['six_decisions']=stop_evidence(trial)
    row['obsolete']=sum('obsolete_goal' in e for e in trial['events'])
    row['strict06']=all(row[k] for k in ('strict_deployment','sync_verified','snapshot_verified',
                                         'local40_verified','six_decisions'))
    reasons=[k for k in ('qualified','sil_verified','sync_verified','snapshot_verified','local40_verified',
                         'finish_supported','six_decisions','full_quality','control_timely','decision_timely') if not row[k]]
    if host.get('refresh'):
        row['karto_fast_cars']=sum('ROSOrinKarto06b ' in log for log in logs)
        row['smear_cars']=sum('ROSOrinKarto06b smear=1 node=' in log for log in logs)
        row['early_returns']=sum(e[2]=='early_seed_return' for e in trial['events'])
        row['controller_affinity']=host['controller_affinity']
        actual=sorted(host['controller_affinity'].values())
        if host.get('integrated'):
            pool=order['controller_pool']
            scheduled=(len(set(pool))==host['cores']==14 and actual==[pool]*3
                       and order['early'] and order['karto_smear'] and row['smear_cars']==3
                       and order.get('shared_turn',False)==host.get('shared_turn',False))
        else:
            scheduled=(actual==[[cpu] for cpu in order['control_cpus']]
                       and len(set(order['control_cpus']))==3 and not row['smear_cars'])
        row['refresh_verified']=(order.get('finish')=='frontier_refresh' and scheduled
            and row['karto_fast_cars']==(3 if order.get('karto_fast') else 0))
        row['reviews']=sum(e[2]=='frontier_refresh' for e in trial['events'])
        row['refreshed_cancel']=sum(e[2]=='frontier_refresh' and e[3]['status']=='request_cancel'
                                     for e in trial['events'])
        if not row['refresh_verified']:
            row['strict06']=False
            reasons.append('refresh_verified')
    if not row['successes'] or row['successes']!=row['within_10cm']:
        reasons.append('arrival')
    if row['profile'] in ('dynamic','crossing','combo') and not (row.get('panel_encounter') and (row.get('panel_min_gap_m') or 0)>0):
        reasons.append('panel')
    if row['fault_case']:
        reasons.append('injected')
    if not reasons and not row['strict_deployment']:
        reasons.append('deployment')
    row['rejections']=' '.join(reasons)
    return row


def main(batch):
    if (HERE/(batch+'.exit')).exists():
        plan=[dict(name=batch)]
    else:
        with (HERE/(batch+'.csv')).open() as f:
            plan=list(csv.DictReader(f))
    records=[read(path) for path in HERE.glob('*.exit')]
    closed={r['name']:r for r in records}
    rows=[]
    for task in plan:
        name=task['name']
        if name not in closed:
            print(name,'pending',flush=True)
            continue
        path=HERE/name/'joint-audit.json'
        if path.is_file():
            row=read(path)
        else:
            row=grade(closed[name],records)
            path.write_text(json.dumps(row,indent=2,allow_nan=False)+'\n')
        rows.append(row)
        print(name,row.get('reason'),row.get('T98_s'),row.get('within_10cm'),row.get('successes'),
              row['strict06'],row.get('rejections'),row['failures'],flush=True)
    if rows:
        dst=HERE/(batch+'-results.csv')
        temp=dst.with_suffix('.tmp')
        with temp.open('w',newline='') as f:
            writer=csv.DictWriter(f,list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
            writer.writeheader()
            for row in rows:
                writer.writerow({k:json.dumps(v,separators=(',',':')) if isinstance(v,(dict,list)) else v
                                 for k,v in row.items()})
        temp.replace(dst)


if __name__=='__main__':
    for batch in sys.argv[1:]:
        main(batch)
