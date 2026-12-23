"""Offline tbw22 reports. Run only after the serial executor releases its lock.

Capture and deadline use [G20, autonomy end). All intervals are simulation
seconds. Successful late receipts stay separate from application omissions.
Arm means weight runs equally. Paired intervals resample matched blocks
within each map, keeping the observed number of comparable pairs by map.
"""
import argparse
from collections import Counter, defaultdict
import csv
import fcntl
import json
from pathlib import Path
from statistics import fmean, median
import subprocess

import numpy as np

from tools.tb_comm import wire
from tools.tb_comm.metrics import measure
from tools.tb_comm.summarize import classify, ID, SEEDS, STATES, TIMES, VALID
from tools.tb_stable.__main__ import witness
from .radio import ROOT, profile


STUDY = ROOT/'local-runs/tbw22'
OUTPUT = ROOT/'results/tb-wifi'
START = 20_000_000_000
REPLICATES = 10000
BOOTSTRAP_SEED = 20261222
MATCH = ('map','physics_seed','network_seed','native_rng_run','starts','world_sha256','decision_period_s')
BASE = (*TIMES,'local_accept_median_s','accept_reply_median_s','map_age_mean_s','pose_age_mean_s',
        'route_age_mean_s','pending_fraction','no_goal_fraction','stationary_fraction',
        'deferred_decisions','expired_map_decisions','missing_route_decisions','motion_m',
        'trajectory_overlap','keep','wait')
LATENCY = tuple(f'{stage}_{key}_s' for stage in ('capture_to_release','capture_to_tcp','write_to_tcp',
                'write_wait','tick','fifo_poll') for key in ('mean','p50','p95'))
RADIO = ('mac_retry_fraction','mac_retries','mac_attempts','mac_drops','tcp_retx','max_queue',
         'sta_rx_dbm','tx_fraction','background_tx_fraction','background_retry_fraction')
COMPARE = (*BASE,*LATENCY,'offered_mbps','cross_end_fraction','application_loss_fraction',*RADIO)
TOTALS = ('requests','local_accept_n','accept_reply_n','offered','received_in_window','released_in_window',
          'cross_end','application_lost','deferred_decisions','blocked_robot_slots','protection_halts',
          'mac_attempts','mac_retries','mac_drops','tcp_retx','background_attempts','background_retries')


def read(path):
    return json.loads(path.read_bytes())


def frames(case):
    path = case/'ros-delay-queue.json'
    if path.exists():
        return read(path)['frames']
    with subprocess.Popen(['zstd','-qdc',str(path)+'.zst'],stdout=subprocess.PIPE) as z:
        data = json.load(z.stdout)
        if z.wait()!=0:
            raise ValueError(f'{case.name}: incomplete queue stream')
    return data['frames']


def business(case, end, wifi):
    """Exclude supervisor channels on both arms. D0 has no independent
    ns-3 TCP clock, so its TCP-stage columns are left empty.
    """
    counts = Counter()
    durations = defaultdict(list)
    for frame in frames(case):
        start = frame['capture_sim_ns']
        if not START<=start<end or frame['tcp_channel']==0:
            continue
        counts['offered'] += 1
        counts['offered_mr3_bytes'] += frame['tcp_bytes']
        counts['offered_payload_bytes'] += frame['bytes']
        if wifi and frame['wifi_rx_ns']<end:
            durations['capture_to_tcp'].append(frame['wifi_rx_ns']-start)
        release = frame.get('release_sim_ns')
        if release is None or 'comm_drop_cdr_sha256' in frame:
            counts['application_lost'] += 1
        elif release>=end:
            counts['cross_end'] += 1
        else:
            counts['released_in_window'] += 1
            counts['released_payload_bytes'] += frame['bytes']
            durations['capture_to_release'].append(release-start)
    n = counts['offered']
    row = {k:counts[k] for k in ('offered','offered_mr3_bytes','offered_payload_bytes',
                                'released_payload_bytes','released_in_window','cross_end','application_lost')}
    row.update(offered_mbps=counts['offered_mr3_bytes']*8000/(end-START),
               cross_end_fraction=counts['cross_end']/n if n else None,
               application_loss_fraction=counts['application_lost']/n if n else None)
    if wifi:
        row['received_in_window'] = len(durations['capture_to_tcp'])
        row['tcp_cross_end'] = n-row['received_in_window']
    for stage,values in durations.items():
        dist = wire.distribution(values)
        for key in ('mean','p50','p95'):
            row[f'{stage}_{key}_s'] = dist[key]
    return row


def radio_stats(case, ev, end):
    air = ev['air']
    last = {}
    with (case/'wifi/ticks.csv').open() as stream:
        for line in csv.DictReader(stream):
            if int(line['end_ns'])>end:
                break
            last[int(line['node'])] = line
    horizon = air['radio']['end_ns']
    if set(last)!=set(range(5)) or any(int(v['end_ns'])!=horizon for v in last.values()):
        raise ValueError('Unexpected radio counter window')
    row = dict(radio_end_g=horizon/1e9,air_witness=air['e2e']['status'])
    # TX durations are summed across radios, including control traffic.
    # Concurrent transmissions can overlap. This is not CCA busy time.
    for prefix,indices in (('',range(4)),('background_',[4])):
        def total(key):
            return sum(int(last[i][key]) for i in indices)
        attempts = total('data_mpdu')
        retries = total('retries')
        tag = prefix or 'mac_'
        row[tag+'attempts'] = attempts
        row[tag+'retries'] = retries
        row[tag+'retry_fraction'] = retries/attempts if attempts else None
        row[tag+'drops'] = total('mac_drop')
        row[prefix+'max_queue'] = max(int(last[i]['max_queue']) for i in indices)
        row[prefix+'tx_fraction'] = total('tx_air_ns')/(horizon-START)
        row[prefix+'tx_ppdu'] = total('tx_ppdu')
    row['tcp_retx'] = air['radio']['ap_and_robots']['tcp_retx']
    row['background_udp_sent'] = air['radio']['interference_sent']
    row['background_udp_received'] = air['radio']['interference_received']
    # Received data at the three STAs only. Failed decodes have no RSSI.
    n = sum(int(last[i]['rx_signal_n']) for i in (1,2,3))
    row['sta_rx_samples'] = n
    row['sta_rx_dbm'] = sum(float(last[i]['rx_signal_sum_dbm']) for i in (1,2,3))/n if n else None
    for stage,key in (('write_to_tcp','tcp_s'),('write_wait','enqueue_s'),
                      ('tick','tick_s'),('fifo_poll','fifo_poll_s')):
        for stat in ('mean','p50','p95'):
            row[f'{stage}_{stat}_s'] = ev[key][stat]
    return row


def attempt(plan,slot,event,original):
    if any(event[k]!=slot[k] for k in ID):
        raise ValueError('Unmatched work order')
    task = STUDY.parent/slot['task']
    case = task/slot['case']
    baseline = task/'audit'/f'{case.name}.json'
    path = task/'comm-audit'/baseline.name
    audit = read(baseline) if baseline.exists() else {}
    proof = read(path) if path.exists() else {}
    wifi = slot.get('tb_wifi')
    if (any(order[k]!=slot[k] for order in (audit,proof) if order for k in ('case','session'))
            or audit and (audit['map']!=slot['map'] or audit['fixed_seeds']!={k:slot[k] for k in SEEDS})
            or proof and (proof['tb_comm']!=wire.profile('d0',slot['physics_seed'])
                          or proof.get('tb_wifi')!=wifi)):
        raise ValueError(f'{task.name}: input binding differs from plan')
    verified = event['state']=='AUDITED'
    details = measure(case,qualified=verified)
    outcome = classify(audit,details)
    valid = outcome in VALID
    row = {k:slot[k] for k in (*ID,'map',*SEEDS)}
    row.update(main_position=original['position'],main_task=original['task'],execution_state=event['state'],
               comm_state=proof.get('state'),outcome=outcome,qualified=valid,
               engine_error=proof.get('error') or event.get('error'),
               audit=str(baseline.relative_to(ROOT)) if baseline.exists() else None,
               comm_audit=str(path.relative_to(ROOT)) if path.exists() else None)
    row.update(details)
    coverage = audit.get('coverage',{})
    for k in TIMES:
        row[k] = coverage.get(k) if valid else None
        row['excluded_'+k] = None if valid else coverage.get(k)
    if audit:
        row.update(positive_contact=audit['positive_contact'],ros_qualified=audit['contact']['ros_qualified'],
                   native_qualified=audit['contact']['native_qualified'],decisions=audit['totals']['decisions'])
    if not valid:
        return row
    ready = read(task/'ready'/baseline.name)
    if (proof['state']!='VERIFIED' or ready['tb_stable']!=plan['tb_stable']
            or ready.get('tb_wifi')!=wifi or ready['network']['session_id']!=slot['session']
            or proof['evidence']['stability']!=witness(case,slot['physics_seed'])):
        raise ValueError(f'{task.name}: invalid communication or process evidence')
    row['stability_verified'] = True
    row['robot_s'] = 3*row['window_s']
    for key in STATES:
        if row.get(key+'_s') is not None:
            row[key+'_fraction'] = row[key+'_s']/row['robot_s']
    end = round(audit['actual_window']['end']*1e9)
    row.update(business(case,end,wifi))
    ev = proof['evidence']
    if wifi:
        if (row['offered']!=ev['air']['wire_load']['offered_frames']['business']
                or row['released_in_window']!=ev['in_window'] or row['cross_end']!=ev['cross_end']
                or row['received_in_window']!=ev['air']['link_timing']['business']['in_window']):
            raise ValueError(f'{task.name}: inconsistent MR3 measurement windows')
        row.update(radio_stats(case,ev,end))
    return row


def completed():
    plan = read(STUDY/'plan.json')
    slots = plan['slots']
    groups = defaultdict(list)
    for s in slots:
        groups[s['block']].append(s)
        if s['arm']!='d0' and s['tb_wifi']!=profile(s['arm'],s['physics_seed'],s['session']):
            raise ValueError('Unexpected Wi-Fi profile')
    for group in groups.values():
        if (sorted(s['arm'] for s in group)!=sorted(plan['entry']) or
                any(s[k]!=group[0][k] for s in group for k in MATCH)):
            raise ValueError('Unmatched geometry, seeds, cadence or arms')
    def last(path):
        if not path.exists():
            return {}
        events = {e['position']:e for e in map(json.loads,path.read_text().splitlines())}
        if any(r['state'] not in ('AUDITED','REVIEW') for r in events.values()):
            raise SystemExit('An order is not closed')
        return events
    with (STUDY/'serial.lock').open() as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('The serial executor is active')
        events = last(STUDY/'execution.jsonl')
        if set(events)!=set(range(1,len(slots)+1)):
            raise SystemExit('The primary study is incomplete')
        original = [attempt(plan,s,events[s['position']],s) for s in slots]
        selected = list(original)
        extras = []
        for pos,event in last(STUDY/'supplemental-execution.jsonl').items():
            i = pos-101
            if not 0<=i<len(slots) or original[i]['outcome']!='engineering_error':
                raise ValueError('Unexpected supplemental order')
            s = slots[i]
            slot = dict(s,phase='supplemental',task=f'tbw22s{i+1:02d}',position=pos,session=s['session']+100)
            if 'tb_wifi' in s:
                slot['tb_wifi'] = dict(s['tb_wifi'],session=slot['session'])
            extra = attempt(plan,slot,event,s)
            extras.append(extra)
            if extra['qualified']:
                selected[i] = extra
    for row in original+extras:
        row['used_with_supplement'] = row['qualified'] and row is selected[row['main_position']-1]
    return plan,original+extras,dict(original=original,with_supplement=selected)


def summarize(label,rows):
    for arm in dict.fromkeys(r['arm'] for r in rows):
        group = [r for r in rows if r['arm']==arm]
        valid = [r for r in group if r['qualified']]
        row = dict(analysis=label,arm=arm,positions=len(group),qualified=len(valid),
                   supplements=sum(r['phase']=='supplemental' for r in group))
        for outcome in (*VALID,'engineering_error','protection','missing_data'):
            row[outcome] = sum(r['outcome']==outcome for r in group)
        for key in TOTALS:
            population = group if key=='protection_halts' else valid
            values = [r[key] for r in population if r.get(key) is not None]
            row['total_'+key] = sum(values) if values else None
        for key in (*COMPARE,'window_s','mask_age_max_s','background_max_queue','background_attempts',
                    'background_retries','background_udp_sent','background_udp_received'):
            values = [r[key] for r in valid if r.get(key) is not None]
            row['n_'+key] = len(values)
            row['mean_'+key] = fmean(values) if values else None
        yield row


def pair(label,a,b,keys=COMPARE):
    if any(a[k]!=b[k] for k in ('map','block','physics_seed')):
        raise ValueError('Inconsistent comparison block')
    valid = a['qualified'] and b['qualified']
    row = dict(analysis=label,arm=a['arm'],control=b['arm'],block=a['block'],map=a['map'],
               physics_seed=a['physics_seed'],task=a['task'],control_task=b['task'],
               outcome=a['outcome'],control_outcome=b['outcome'],pair_qualified=valid)
    for k in keys:
        x,y = a.get(k),b.get(k)
        if k in TIMES:
            row[k],row['control_'+k] = x,y
        row['delta_'+k] = round(x-y,9) if valid and x is not None and y is not None else None
    return row


def paired(plan,label,rows):
    index = {(r['block'],r['arm']):r for r in rows}
    for row in rows:
        for control in plan['controls'].get(row['arm'],[]):
            yield pair(label,row,index[row['block'],control])


def interval(values, strata):
    """Percentile interval of the paired mean. Never resample frames or robots."""
    rng = np.random.default_rng(BOOTSTRAP_SEED)
    samples = np.zeros(REPLICATES)
    for name in sorted(set(strata)):
        v = [x for x,m in zip(values,strata) if m==name]
        if len(v)<2:
            return None,None
        samples += rng.choice(v,(REPLICATES,len(v))).sum(axis=1)
    return np.quantile(samples/len(values),[.025,.975]).tolist()


def effects(pairs):
    grouped = defaultdict(list)
    for row in pairs:
        for scope in ('both',row['map']):
            grouped[row['analysis'],row['arm'],row['control'],scope].append(row)
    for (label,arm,control,scope),group in grouped.items():
        valid = [r for r in group if r['pair_qualified']]
        for key in COMPARE:
            observed = [r for r in valid if r['delta_'+key] is not None]
            if not observed and key not in TIMES:
                continue
            values = [r['delta_'+key] for r in observed]
            low,high = interval(values,[r['map'] for r in observed]) if values else (None,None)
            yield dict(analysis=label,arm=arm,control=control,map=scope,metric=key,
                       positions=len(group),qualified_pairs=len(valid),n=len(values),
                       negative=sum(v<0 for v in values),equal=values.count(0),
                       positive=sum(v>0 for v in values),
                       mean_delta=fmean(values) if values else None,
                       median_delta=median(values) if values else None,
                       bootstrap_mean_low_95=low,bootstrap_mean_high_95=high)


def historical(cohorts):
    """A separate, descriptive check restricted to the four repeated starts/seeds."""
    fields = (*BASE,'capture_to_release_mean_s','capture_to_release_p95_s')
    blocks = ('w1','x1','w2','x2')
    history = read(ROOT/'local-runs/tbre21/plan.json')
    with (ROOT/'results/tb-comm-stable/attempts.csv').open() as stream:
        old = list(csv.DictReader(stream))
    earlier = {}
    repeats = {}
    for r in old:
        key = r['block'],r['arm']
        s = history['slots'][int(r['main_position'])-1]
        if (s['block'],s['arm'],str(s['physics_seed']))!=(*key,r['physics_seed']):
            raise ValueError('Wrong historical slot')
        row = dict(task=r['task'],outcome=r['outcome'],block=r['block'],arm=r['arm'],
                   qualified=r['qualified']=='True',map=r['map'],physics_seed=s['physics_seed'])
        row['manual'] = {k:r[k] for k in ('nominal_s','amplitude_s','omission_probability',
                                         'maps_loss_rate','plans_loss_rate')}
        if row['qualified']:
            row.update({k:float(r[k]) if r[k] else None for k in BASE})
            case = ROOT/'local-runs'/r['task']/r['case']
            link = business(case,round((20+float(r['window_s']))*1e9),False)
            row.update({k:link.get(k) for k in fields if k.startswith('capture_to_release')})
        if r['phase']!='supplemental':
            earlier[key] = row
        elif r['used_with_supplement']=='True':
            repeats[key] = row
    for label,rows in cohorts.items():
        index = {(r['block'],r['arm']):r for r in rows}
        reference = earlier if label=='original' else {**earlier,**repeats}
        for block in blocks:
            current,prior = index[block,'d0'],reference[block,'d0']
            yield dict(comparison='new_d0_minus_prior_d0',**pair(label,current,prior,fields))
            for arm,control in history['controls'].items():
                item = reference[block,arm]
                yield dict(comparison='prior_manual',**item['manual'],
                           **pair(label,item,reference[block,control],fields))
            for arm in ('good','poor','weak'):
                if (block,arm) in index:
                    yield dict(comparison='new_wifi',**pair(label,index[block,arm],current,fields))


def write(path,rows):
    with path.open('x',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),
                                lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write',action='store_true',help='Create five tables under results/tb-wifi')
    args = parser.parse_args()
    plan,attempts,cohorts = completed()
    summary = [r for label,rows in cohorts.items() for r in summarize(label,rows)]
    pairs = [r for label,rows in cohorts.items() for r in paired(plan,label,rows)]
    contrasts = list(effects(pairs))
    if args.write:
        tables = dict(attempts=attempts,summary=summary,pairs=pairs,effects=contrasts,
                      historical=list(historical(cohorts)))
        OUTPUT.mkdir(exist_ok=True)
        for name,data in tables.items():
            write(OUTPUT/f'{name}.csv',data)
    for r in summary:
        print(r['analysis'],r['arm'],r['positions'],r['qualified'],r['reached'])
    for r in contrasts:
        if r['metric']=='T98_s' and r['map']=='both':
            print(r['analysis'],r['arm'],r['control'],r['n'],r['mean_delta'],
                  r['bootstrap_mean_low_95'],r['bootstrap_mean_high_95'])


if __name__=='__main__':
    main()
