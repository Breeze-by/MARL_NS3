"""Refresh the closed deployment matrix. Invoke via ./ros.sh python3 -B -m study.deploy05.validate_sil.

Hardware counters witness simulator forwarding, not DDS delivery at the subscriber.
The HQ bridge must carry only clock. Endpoint seen records witness actual business
delivery. Resource fields are launch affinity and elapsed/pacing measurements;
they do not imply CPU utilization, RSS or physical Jetson measurements.
"""
from collections import Counter
import csv
import json
from math import ceil
from pathlib import Path

from study.deploy05.grade import HERE, audit

INPUTS=('contacts','imu/data_raw','joint_states','odom_raw','drive_diagnostics','scan')
OUTPUTS=('guarded_cmd_vel','motion_stop')
MS=1_000_000


def read(path):
    return json.loads(path.read_text())


def cables(folder,base,trial):
    data={}
    domains=trial['simulator']==base
    pids=set()
    counts_ok=True
    for i in range(4):
        app=read(folder/f'app{i}.json')
        pids.add(app['pid'])
        pairs=[]
        counts={}
        for line in (folder/f'hardware{i}.log').read_text().splitlines():
            fields=line.split()
            if len(fields)!=2:
                continue
            if fields[0].isdigit():
                pairs.append(tuple(map(int,fields)))
            elif fields[0].startswith('/'):
                counts[fields[0]]=int(fields[1])
        domain=base+1+i
        domains &= pairs==[(base,domain)] and trial['domains'][str(i)]==app['domain']==domain
        expected={'/clock'}
        if i:
            expected.update(f'/tb{i}/{k}' for k in INPUTS+OUTPUTS)
        complete=set(counts)==expected and all(v>0 for v in counts.values())
        counts_ok &= complete
        if i==0:
            data['hq_clock_only']=complete
        data[f'app{i}_pid']=app['pid']
        data[f'app{i}_domain']=app['domain']
        data[f'hw{i}_counts']=counts
        data[f'hw{i}_complete']=complete
    data.update(domain_match=domains,hardware_complete=counts_ok,distinct_apps=len(pids)==4)
    return data


def network(folder,trial):
    summary=read(folder/'wifi/summary.json')
    with (folder/'wifi/txrx.csv').open() as stream:
        raw={int(r['id']):r for r in csv.DictReader(stream)}
    n=len(raw)
    messages=Counter()
    ages=[]
    tcp=[]
    gaps={1:[],2:[],3:[]}
    matched=True
    with (folder/'deliveries.jsonl').open() as stream:
        for key,source,rx,stamp,src,dst,kind,seq in map(json.loads,stream):
            item=raw.pop(key,None)
            if item is None:
                matched=False
                continue
            robot=src or dst
            flow=20*robot+(1 if src else 10)
            matched &= (robot in gaps and (src==0)!=(dst==0)
                        and tuple(int(item[k]) for k in ('src','dst','rx_ns','channel','flow'))
                        ==(src,dst,rx,robot,flow))
            if kind.startswith(('unapplied_','drain_')):
                messages[kind.split('_')[0]]+=1
                continue
            matched &= source<=rx<=stamp
            messages[kind]+=1
            if trial['start'] and trial['start']<=stamp<=trial['end']:
                ages.append((stamp-source)/MS)
                tcp.append((rx-int(item['capture_ns']))/MS)
                if kind=='heartbeat':
                    gaps[dst].append((stamp,source))
    def p95(values):
        return sorted(values)[ceil(.95*len(values))-1] if values else None
    data=dict(tcp_verified=matched and not raw and n==summary['frames_in']==summary['frames_out']
              and summary['clean'] and summary['bytes_in']==summary['bytes_out'],
              radio_bytes=summary['bytes_out'],message_counts=dict(messages),
              app_age_p95_ms=p95(ages),app_age_max_ms=max(ages,default=None),tcp_p95_ms=p95(tcp),
              tcp_max_ms=max(tcp,default=None),heartbeat_all_cars=all(gaps.values()))
    for i,samples in gaps.items():
        data[f'tb{i}_window_max_age_ms']=max(((a-s)/MS for a,s in samples),default=None)
        data[f'tb{i}_window_max_gap_ms']=max(((b[0]-a[0])/MS for a,b in zip(samples,samples[1:])),default=None)
    return data


def validate(host,records,root=HERE):
    name=host['name']
    folder=root/name
    row=dict(id=name,slot=host['slot'],sil=host['sil'],profile=host['profile'],fault=host['fault'],
             fault_case=host['fault']!='none',base_domain=host['domain'],requested_cores=host['cores'],
             host_code=host['code'],host_wall_s=host['end']-host['start'],budget_s=host['budget'],
             overlapping_closed_runs=sum(r['name']!=name and r['end']>host['start'] and
                                         r['start']<host['end'] for r in records),
             qualified=False,strict_complete=False,strict_deployment=False)
    missing=[f for f in ('exit.json','trial.json','order.json','wifi/exit.json','deliveries.jsonl',
                          'wifi/summary.json','maps.jsonl.gz') if not (folder/f).exists()]
    if missing:
        return dict(row,failures='missing closure or evidence: '+','.join(missing))
    order,trial=read(folder/'order.json'),read(folder/'trial.json')
    if not trial['start'] and len(trial['cars'])<3:
        return dict(row,reason=trial['reason'],sil_verified=False,
                    failures='incomplete_bringup',started_cars=len(trial['cars']))
    if not (folder/'audit.json').exists():
        audit(folder)
    info=read(folder/'audit.json')
    row.update(info)
    row.update(info['checks'])
    row['repair']=order.get('repair',False)
    row['calibrated']=order.get('calibrated',False)
    row['target_spacing_m']=order.get('target_spacing_m',.70)
    row['prompt_radio']=order.get('prompt_radio',False)
    row['estimate_bias']=order.get('estimate_bias',True)
    row['moving_guard']=order.get('moving_guard',False)
    row['edge_check']=order.get('edge_check',False)
    for ev in ('hold','released','authorize','reobserve_return','rescan_result'):
        row[ev]=sum(1 for e in trial['events'] if e[2]==ev)
    row['moving_pauses']=sum(log.read_text().count('Moving hold sim_ns=')
                             for log in folder.glob('gate[123].log'))
    row['bias_witness']=sum(f"complementary filter do_bias_estimation={row['estimate_bias']}"
                            in log.read_text() for log in folder.glob('tb[123].log'))
    row['moving_witness']=sum('Moving obstacle hold enabled edges=True' in log.read_text()
                              for log in folder.glob('gate[123].log'))
    row['planner_warnings']=sum(log.read_text().count('Planner loop missed')
                                for log in folder.glob('tb[123].log'))
    resource=root/(name+'.resources.csv')
    if resource.exists():
        with resource.open() as stream:
            samples=list(csv.DictReader(stream))
        if samples:
            row['peak_summed_rss_mib']=max(float(x['rss_mib']) for x in samples)
            row['peak_cpu_cores_2s']=max(((float(y['cpu_s'])-float(x['cpu_s']))/
                    (float(y['host_s'])-float(x['host_s'])) for x,y in zip(samples,samples[1:])
                    if x['processes']==y['processes']),default=None)
    row['host_matches_order']=all(host[k]==order[k] for k in ('profile','fault','sil','budget'))
    row.update(network(folder,trial))
    if host['sil']:
        row.update(cables(folder,host['domain'],trial))
        row['sil_verified']=all(row[k] for k in ('domain_match','hardware_complete','distinct_apps',
             'application_receipts','tcp_verified','radio','receipts','clean_exit','host_exit'))
    if (folder/'panel.csv').exists() and not (folder/'panel-audit.json').exists():
        from study.deploy05.dynamic_fixture import measure
        measure(folder)
    if (folder/'panel-audit.json').exists():
        panel=read(folder/'panel-audit.json')
        row['panel_holds_confirmed']=sum(c.get('holds_with_panel',0) for c in panel['cars'].values())
        row['panel_near_scans']=sum(c.get('near_scans',0) for c in panel['cars'].values())
        row.update(panel_encounter=panel['moving_front_encounter'],
                   panel_min_gap_m=min((v['min_gap_m'] for v in panel['cars'].values()
                                        if v.get('min_gap_m') is not None),default=None))
    row['strict_deployment']=bool(not row['fault_case'] and row['strict_complete'] and
         row['host_matches_order'] and row['tcp_verified'] and row['heartbeat_all_cars'] and
         (not host['sil'] or row['sil_verified']) and
         (not order.get('field') or (row['bias_witness']==3 and row['moving_witness']==3)) and
         (host['profile'] not in ('dynamic','crossing','combo') or (row.get('panel_encounter') and (row.get('panel_min_gap_m') or 0)>0)))
    return row


def main():
    records=sorted((read(path) for path in HERE.glob('*.exit')),key=lambda r:r['start'])
    rows=[]
    for host in records:
        try:
            row=validate(host,records)
        except (FileNotFoundError,ValueError,KeyError) as error:
            # Preserve incomplete and rejected trials as separate failed rows.
            row=dict(id=host['name'],host_code=host['code'],sil=host['sil'],slot=host['slot'],
                     fault=host['fault'],fault_case=host['fault']!='none',profile=host['profile'],
                     qualified=False,strict_complete=False,strict_deployment=False,
                     failures=f'{type(error).__name__}: {error}')
        rows.append(row)
        print(row['id'],row.get('reason'),row['qualified'],row.get('sil_verified'),
              row['strict_deployment'],row['failures'],flush=True)
    path=HERE/'deployments.csv'
    tmp=path.with_suffix('.tmp')
    with tmp.open('w',newline='') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
        w.writeheader()
        for row in rows:
            w.writerow({k:json.dumps(v,ensure_ascii=False,separators=(',',':')) if isinstance(v,(dict,list)) else v
                        for k,v in row.items()})
    tmp.replace(path)


if __name__=='__main__':
    main()
