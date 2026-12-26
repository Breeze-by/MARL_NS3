"""Offline report for the closed tbcp25 orders. No launching, retries or archive changes.

Raw-equivalent MR3 means the same run's logical traffic with headers but before
compression, not a separate historical run. Historical time deltas are compact
minus the matching tbrf25 run. Count pre-end admissions even across the stop.
Only complete T98 misses contribute 120 s to restricted_s. Failed orders
are retained with their source status and excluded from paired performance.
Movement deltas use only [G20, earlier autonomy end). Individual attempt
totals, traffic rates and task outcomes use each run's actual window.
"""
import argparse
from collections import Counter,defaultdict
import csv
import json
from pathlib import Path
import re
from statistics import fmean,median

from tools.tb_comm.metrics import NS,ROBOTS,goal_times
from tools.tb_hold import traffic,wireless
from tools.tb_hold.paired import read,write
from tools.tb_hold.volume_codec import KINDS
from tools.tb_sync.inputs import read as raw
from tools.tb_wifi.design import VALID
from .codec import FLOWS
from .gateway import PROFILE


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/'local-runs/tbcp25'
OUT = ROOT/'results/tb-traffic/closed'
TARGET = re.compile(rb'\{"sequence": \d+, "sender": \d, "receiver": \d, "flow": (?:'+
                    b'|'.join(str(f).encode() for f in sorted(FLOWS))+rb'), [^{}]+\}')


def load(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def traffic_rows(case,row,evidence):
    """Per-family logical lengths and independent native TCP admission totals."""
    window,flows = traffic.measure(row)
    proof = evidence['compact']
    end = round(row['end_g']*NS)
    counts = defaultdict(Counter)
    for m in TARGET.finditer(raw(case/'ros-delay-queue.json')):
        item = json.loads(m.group())
        if 20*NS<=item['wifi_admit_ns']<end:
            counts[item['flow']].update(frames=1,raw_mr3_bytes=item['logical_mr3_bytes'],
                wire_mr3_bytes=item['tcp_bytes'],compressed_frames=item['compressed'])
    families = defaultdict(Counter)
    for f in flows:
        if f['scope']!='business':
            continue
        flow = f['flow']
        if flow in FLOWS:
            c = counts[flow]
            if c['frames']!=f['frames'] or c['wire_mr3_bytes']!=f['mr3_bytes']:
                raise ValueError(f'{case}: unmatched wire delivery for {flow}')
            families[KINDS[flow%20]].update(c)
        else:
            families['other'].update(frames=f['frames'],compressed_frames=0,
                raw_mr3_bytes=f['mr3_bytes'],wire_mr3_bytes=f['mr3_bytes'])
    total = sum(families.values(),Counter())
    if (proof['profile']!=PROFILE or total['frames']!=proof['business_frames']
            or total['frames']-families['other']['frames']!=proof['checked_frames']
            or any(total[k]!=proof[k] for k in ('raw_mr3_bytes','wire_mr3_bytes','compressed_frames'))):
        raise ValueError(f'{case}: compact accounting differs from independent audit')
    info = {k:row[k] for k in ('task','block','arm','retest_of','window_s')}
    def sizes(c):
        before,after = c['raw_mr3_bytes'],c['wire_mr3_bytes']
        return dict(frames=c['frames'],compressed_frames=c['compressed_frames'],
                    raw_mr3_bytes=before,wire_mr3_bytes=after,saved_bytes=before-after,
                    saved_fraction=(before-after)/before if before else None,
                    raw_mbps=before*8e-6/row['window_s'],wire_mbps=after*8e-6/row['window_s'])
    row.update(**sizes(total),checked_frames=proof['checked_frames'],cross_end=window['cross_end'],
               uplink_mbps=window['uplink_mbps'],downlink_mbps=window['downlink_mbps'],
               uplink_mr3_bytes=window['uplink_mr3_bytes'],downlink_mr3_bytes=window['downlink_mr3_bytes'])
    rows = [dict(info,kind=k,**sizes(families[k])) for k in (*KINDS.values(),'other')]
    for purpose,label in (('feedback','feedback'),('tf','tf'),('odom','odom'),('peer_keepout_state','health')):
        selected = [r for r in flows if r['purpose']==purpose]
        rows[-1][label+'_mr3_bytes'] = sum(r['mr3_bytes'] for r in selected)
        rows[-1][label+'_frames'] = sum(r['frames'] for r in selected)
    return rows


def delivery(task,row):
    """Mask counts use source generation phase. Received goals use the actual consumer clock."""
    audit = read(task/'audit'/f"{row['case']}.json")
    masks = Counter()
    for source in audit['gateway']['continuity']['masks'].values():
        masks.update(source['phases']['autonomy'])
    row.update({f'mask_{k}':masks[k] for k in ('source','enqueued','received','accepted','bridge_forwarded')})
    row.update({k:audit['totals'].get(k,0) for k in ('decisions','selected','requested','succeeded','open_at_cutoff')})
    row['terminal_receipts'] = sum(a.get('terminal_g') is not None and a['terminal_g']<=row['end_g']
                                   for a in audit['actions'].values())
    local,replies = [],[]
    for robot in ROBOTS:
        actions = {uid:a for uid,a in audit['actions'].items() if a['robot']==robot}
        events = audit['gateway']['robots'][robot]['ports']['motion']['events']
        _,latency,confirmation = goal_times(actions,events,20,row['end_g'])
        local.extend(latency)
        replies.extend(confirmation)
    row.update(local_accepted=len(local),acceptance_replies=len(replies),
               local_accept_median_s=median(local) if local else None,
               accept_reply_median_s=median(replies) if replies else None)


def common_motion(row,stop):
    if stop==float(row['end_g']):
        return row
    task = STUDY.parent/row['task']
    track = wireless.tracks(task/row['case'],read(task/'audit'/f"{row['case']}.json"))
    return wireless.team([track(r,20,stop) for r in ROBOTS])


def compare(phase,new,old,new_ready,old_rates):
    qualified = old is not None and old['outcome'] in VALID and new['outcome'] in VALID
    result = dict(cohort=phase,arm=new['arm'],block=new['block'],physics_seed=new['physics_seed'],
                  historical=old['task'] if old else '',compact=new['task'],qualified=qualified,
                  historical_status=old['outcome'] if old else 'no_valid_reference',
                  compact_status=new['outcome'],compact_retest_of=new['retest_of'],
                  historical_retest_of=old['retest_of'] if old else '')
    if not qualified:
        return result
    a = read(ROOT/'local-runs'/old['task']/'ready'/f"{old['case']}.json")
    b = new_ready
    if (old['case']!=new['case'] or old['arm']!=new['arm'] or
            any(a[k]!=b[k] for k in ('common_start_xy_yaw','world_sha256','fixed_seeds','exp05_maps','tb_comm','tb_hold'))
            or dict(a['tb_wifi'],session=b['tb_wifi']['session'])!=b['tb_wifi']):
        raise ValueError(f"{new['task']}: different historical settings")
    result['first_sent_same'] = old['first_sent_xy']==new['first_sent_xy']
    for k in ('T95_s','T98_s','restricted_s','wire_mbps','p95_s','map_age_mean_s',
              'requests','accepted','stale_mask_events',
              'mask_source','mask_bridge_forwarded','acceptance_replies','accept_reply_median_s'):
        prev = old_rates[old['task']]['mbps'] if k=='wire_mbps' else old[k]
        current = new[k]
        result['historical_'+k] = prev
        result['compact_'+k] = current
        if prev not in ('',None) and current is not None:
            result['delta_'+k] = current-float(prev)
    stop = min(old['end_g'],new['end_g'])
    result.update(common_end_g=stop,common_s=stop-20)
    old_motion,new_motion = (common_motion(r,stop) for r in (old,new))
    for k in ('distance_m','stationary_fraction'):
        result['historical_common_'+k]=float(old_motion[k])
        result['compact_common_'+k]=new_motion[k]
        result['delta_common_'+k]=new_motion[k]-float(old_motion[k])
    return result


def aggregate(phase,arm,rows,pairs,flows):
    group = [r for r in rows if r['arm']==arm]
    good = [r for r in group if r['outcome'] in VALID]
    matched = [p for p in pairs if p['arm']==arm and p['cohort']==phase and p['qualified']]
    diff = [p['delta_restricted_s'] for p in matched]
    result = dict(cohort=phase,arm=arm,planned=len(group),qualified=len(good),paired=len(diff),
        t95=sum(r['T95_s'] is not None for r in good),t98=sum(r['outcome']=='reached' for r in good),
        positive_contacts=sum(r.get('positive_contact') is True for r in group))
    for outcome in ('not_reached_within_budget','protection','missing_data','engineering_error','pending'):
        result[outcome]=sum(r['outcome']==outcome for r in group)
    if good:
        for k in ('window_s','frames','checked_frames','compressed_frames','raw_mr3_bytes','wire_mr3_bytes',
                  'saved_bytes','mask_enqueued','mask_received','mask_bridge_forwarded','stale_mask_events',
                  'decisions','selected','requested','local_accepted','acceptance_replies','terminal_receipts'):
            result[k]=sum(r[k] for r in good)
        result.update(saved_fraction=result['saved_bytes']/result['raw_mr3_bytes'],
            pooled_raw_mbps=result['raw_mr3_bytes']*8e-6/result['window_s'],
            pooled_wire_mbps=result['wire_mr3_bytes']*8e-6/result['window_s'],
            mean_restricted_s=fmean(r['restricted_s'] for r in good))
    if matched:
        result.update(paired_old_t98=sum(p['historical_status']=='reached' for p in matched),
            paired_compact_t98=sum(p['compact_status']=='reached' for p in matched),
            paired_slower=sum(d>0 for d in diff),paired_faster=sum(d<0 for d in diff),
            paired_ties=diff.count(0),median_delta_restricted_s=median(diff))
        for k in ('restricted_s','wire_mbps','p95_s','common_distance_m','common_stationary_fraction'):
            for label in ('historical','compact','delta'):
                key = label+'_'+k
                result['paired_mean_'+key]=fmean(float(p[key]) for p in matched)
        for threshold in ('T95_s','T98_s'):
            both = [p['delta_'+threshold] for p in matched if 'delta_'+threshold in p]
            result['both_hit_'+threshold+'_n']=len(both)
            result['both_hit_mean_delta_'+threshold]=fmean(both) if both else None
        for label in ('historical','compact'):
            reached = [float(p[label+'_T95_s']) for p in matched if p[label+'_T95_s'] not in ('',None)]
            result['paired_'+label+'_t95']=len(reached)
            result['paired_'+label+'_hit_mean_T95_s']=fmean(reached) if reached else None
            for k in ('requests','accepted','acceptance_replies'):
                result['paired_'+label+'_'+k]=sum(int(p[label+'_'+k]) for p in matched)
    if good:
        ids = {r['task'] for r in good}
        parts = [r for r in flows if r['task'] in ids]
        for direction,kinds in (('uplink',('map','costmap')),('downlink',('mask','shared'))):
            wire = sum(r[direction+'_mr3_bytes'] for r in good)
            before = wire+sum(r['saved_bytes'] for r in parts if r['kind'] in kinds)
            result['pooled_raw_'+direction+'_mbps']=before*8e-6/result['window_s']
            result['pooled_wire_'+direction+'_mbps']=wire*8e-6/result['window_s']
        masks = [r for r in parts if r['kind']=='mask']
        for stage in ('raw','wire'):
            result['mean_mask_'+stage+'_mr3_bytes'] = (sum(r[stage+'_mr3_bytes'] for r in masks)
                                                     /sum(r['frames'] for r in masks))
        for purpose in ('feedback','tf'):
            for unit,total in (('mr3_bytes','wire_mr3_bytes'),('frames','frames')):
                result[purpose+'_'+unit+'_fraction']=sum(r[purpose+'_'+unit] for r in parts
                                                          if r['kind']=='other')/result[total]
    return result


def summarize(output):
    schedule = load(STUDY/'schedule.csv')
    events = {e['task']:e for e in map(json.loads,(STUDY/'execution.jsonl').open())}
    baseline = {r['task']:r for r in load(traffic.SOURCE)}
    old_rates = {r['task']:r for r in load(traffic.OUTPUT/'windows.csv')}
    attempts,flows = [],[]
    first,last,ready = {},{},{}
    for slot in schedule:
        for k in ('position','session','physics_seed'):
            slot[k]=int(slot[k])
        key=slot['arm'],slot['block']
        task=STUDY.parent/slot['task']
        row,context = wireless.completed(task,slot,events.get(task.name,{}),[])
        row['retest_of']=first[key]['task'] if key in first else ''
        if context:
            row.pop('burst_interval_receipts')
            meta,_,_,_=context
            ready[task.name]=meta
            proof = read(task/'comm-audit'/f"{row['case']}.json")
            if meta['tb_compact']!=PROFILE:
                raise ValueError(f'{task}: unrecognized compression mode')
            row.update(comm_state=proof['state'],pcap=proof['evidence']['air']['e2e']['status'],
                       mask_max_age_s=max(v['max_ns'] for v in proof['limits']['robot_mask_age'].values())/NS)
            flows.extend(traffic_rows(task/row['case'],row,proof['evidence']))
            delivery(task,row)
        first.setdefault(key,row)
        if key in last and last[key]['outcome']!='engineering_error':
            raise ValueError(f'{task}: unexpected supplementary attempt')
        last[key]=row
        attempts.append(row)
    for r in baseline.values():
        if r['outcome'] in VALID and r['arm'] in ('good','load:240'):
            r['end_g']=float(r['end_g'])
            delivery(STUDY.parent/r['task'],r)
    pairs,summary = [],[]
    cohorts=[('primary',first,'original_task'),('historical_retests',first,'reference_task')]
    if len(attempts)>len(first):
        cohorts.append(('both_retests',last,'reference_task'))
    for phase,group,ref in cohorts:
        for key,r in group.items():
            old = baseline.get(first[key][ref])
            pairs.append(compare(phase,r,old,ready.get(r['task']),old_rates))
        for arm in ('good','load:240'):
            summary.append(aggregate(phase,arm,group.values(),pairs,flows))
    output.mkdir(parents=True,exist_ok=True)
    for name,records in (('attempts',attempts),('flows',flows),('pairs',pairs),('summary',summary)):
        write(output/f'{name}.csv',records)
    for s in summary:
        print(s['cohort'],s['arm'],s['qualified'],s['paired'],s.get('paired_mean_delta_restricted_s'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=OUT)
    summarize(parser.parse_args().output)
