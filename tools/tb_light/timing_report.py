"""Read closed orders only. Durations and nearest-rank percentiles use milliseconds.

The earlier tbcp25 cohort has no encoder/decoder or robot-domain take timers.
Its recorded maximum permission age covers the armed interval, which can
include shutdown. Bridge age is by mask generation window; clock samples,
local heartbeats and decision metrics are clipped to [G20, autonomy end).
"""
import argparse
from collections import Counter,defaultdict
import csv
import json
from math import ceil
from pathlib import Path
import re
from statistics import fmean

from tools.tb_comm.metrics import NS,ROBOTS,goal_times
from tools.tb_hold.paired import read,write
from tools.tb_sync.inputs import read as raw
from tools.tb_t98.motion import START_NS,CLOCK_QUANTUM_NS
from tools.tb_wifi.design import VALID
from .timing import step_load,verify


ROOT = Path(__file__).resolve().parents[2]
RESULT = ROOT/'results/tb-light'
TICK = CLOCK_QUANTUM_NS
MS = 10**6
KINDS = {1:'map',5:'costmap',10:'mask',13:'shared'}


def load(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def stats(data):
    v = sorted(data)
    n = len(v)
    return dict(n=n,mean=fmean(v),p95=v[ceil(n*.95)-1],p99=v[ceil(n*.99)-1],maximum=v[-1])


def identity(row):
    return {key:row[key] for key in ('task','case','block','profile','arm','outcome')}


def service(case,audit,end,timed):
    """Tie each generated mask to the actual port publication using its bound raw CDR identity."""
    src = {r['mask_cdr_sha256']:(r['robot'],r['bound_state']['sequence'],
           r['original_header']['stamp_sec']*NS+r['original_header']['stamp_nanosec'],
           round(r['bound_state']['generated_sim']*NS))
           for r in map(json.loads,(case/'bound-mask-publications.jsonl').open())}
    ports = read(case/'robot-ports.json')['robots']
    values,rows = defaultdict(list),[]
    result = Counter()
    for robot in ROBOTS:
        p = ports[robot]
        motion = p['motion']
        ages = motion['mask_age']
        result['armed_clock_peak_ms'] = max(result['armed_clock_peak_ms'],ages['max_ns']/MS)
        result['armed_over_600ms_ticks'] += ages['over_600ms_ticks']
        result['stale_mask_events'] += sum(e['kind']=='stale_motion_mask' and START_NS<=e['sim_ns']<end
                                           for e in motion['events'])
        if audit is not None:
            actions = {uid:a for uid,a in audit['actions'].items() if a['robot']==robot}
            _,local,reply = goal_times(actions,motion['events'],20,end/NS)
            values['accept_local_sim_ms'].extend(t*1000 for t in local)
            values['accept_reply_sim_ms'].extend(t*1000 for t in reply)
        takes,checks,take_counts = {},Counter(),Counter()
        receipts = p['mask_cdr_sha256']
        stamp_counts = Counter(src[h][2] for h in receipts)
        if timed:
            for stamp,t,wall in motion['mask_receipts']:
                take_counts[stamp] += 1
                if stamp not in takes:
                    takes[stamp]=(t,wall)
            for t,stamp in motion['mask_age_ticks']:
                if START_NS<=t<end:
                    values['permission_age_sim_ms'].append((t-stamp)/MS)
                    checks[stamp] = max(checks[stamp],t-stamp)
        for index,(digest,t,wall) in enumerate(zip(receipts,p['mask_publish_sim_ns'],
                                                  p['mask_publish_monotonic_ns'],strict=True)):
            owner,sequence,stamp,generated = src[digest]
            if owner!=robot:
                raise ValueError('Mask source/recipient mismatch')
            if not START_NS<=generated<end:
                continue
            row = dict(robot=robot,sequence=sequence,header_ns=stamp,generated_ns=generated,bridge_ns=t,
                       bridge_age_sim_ms=(t-generated)/MS)
            if stamp in checks:
                row['permission_peak_sim_ms']=checks[stamp]/MS
            values['bridge_age_sim_ms'].append(row['bridge_age_sim_ms'])
            result['bridge_after_end'] += t>=end
            result['different_header_stamps'] += generated!=stamp
            if timed:
                result['repeated_header_frames'] += stamp_counts[stamp]>1
                result['duplicate_take_callbacks'] += max(0,take_counts[stamp]-1)
                if stamp in takes:
                    tick,take_wall = takes[stamp]
                    row.update(take_ns=tick,take_age_sim_ms=(tick-generated)/MS)
                    values['take_age_sim_ms'].append(row['take_age_sim_ms'])
                    values['bridge_to_take_wall_ms'].append((take_wall-wall)/MS)
                    result['take_after_end'] += tick>=end
                    result['take_after_end_from_earlier_bridge'] += t<end<=tick
                else:
                    row.update(bridge_wall_ns=wall,bridge_before_end=t<end,header_copies=stamp_counts[stamp])
                    if index+1<len(receipts):
                        next_stamp = src[receipts[index+1]][2]
                        row.update(next_header_ns=next_stamp,next_bridge_ns=p['mask_publish_sim_ns'][index+1],
                                   next_publish_gap_wall_ms=(p['mask_publish_monotonic_ns'][index+1]-wall)/MS,
                                   next_taken=next_stamp in takes,
                                   same_bridge_tick=t==p['mask_publish_sim_ns'][index+1])
            rows.append(row)
    with (case/'controller/allocation-events.jsonl').open() as f:
        for line in f:
            if line.startswith('{"kind": "traditional_real_decision"'):
                o = json.loads(line)['observed_state_and_candidates']
                if START_NS<=round(o['sim_stamp']*NS)<end:
                    values['decision_map_age_sim_ms'].append((o['sim_stamp']-o['map']['stamp'])*1000)
    if timed:
        prev = None
        with (case/'events.jsonl').open() as f:
            for line in f:
                if '"kind": "timing_gateway_received"' not in line:
                    continue
                e = json.loads(line)
                now = e['received_ns']
                if e['sim'] is not None and START_NS<=round(e['sim']*NS)<end:
                    values['gateway_status_wall_ms'].append((now-e['sent_ns'])/MS)
                    if prev is not None:
                        values['gateway_gap_wall_ms'].append((now-prev)/MS)
                prev=now
        result['gateway_gaps_over_300ms'] = sum(t>300 for t in values['gateway_gap_wall_ms'])
        result['permission_ticks_over_800ms'] = sum(t>800 for t in values['permission_age_sim_ms'])
        result['takes_over_800ms'] = sum(t>800 for t in values['take_age_sim_ms'])
        result['bridge_without_take'] = len(rows)-len(values['take_age_sim_ms'])
        result['missing_take_before_end'] = sum(r.get('bridge_before_end',False) for r in rows)
        result['missing_followed_same_tick'] = sum(r.get('same_bridge_tick',False) for r in rows)
        result['missing_followed_by_take'] = sum(r.get('next_taken',False) for r in rows)
    result['bridge_over_800ms'] = sum(t>800 for t in values['bridge_age_sim_ms'])
    return values,dict(result),rows


def flatten(values):
    return {metric+'_'+key:v for metric,data in values.items() if data for key,v in stats(data).items()}


def history(output):
    """Preserve all 22 prior attempts. Failed rounds are diagnostic rows only."""
    rows = []
    for r in load(ROOT/'results/tb-traffic/closed/attempts.csv'):
        case = ROOT/'local-runs'/r['task']/r['case']
        audit = read(case.parent/'audit'/f'{case.name}.json')
        end = round(audit['actual_window']['end']*NS)
        values,summary,_ = service(case,audit,end,False)
        rows.append(dict(identity(dict(r,profile='compact')),qualified=r['outcome'] in VALID,
                         end_g=end/NS,**summary,**flatten(values)))
    output.mkdir(exist_ok=True,parents=True)
    write(output/'timing-prior.csv',rows)


def components(frames,end):
    """All grid admissions in [G20,end), including eventual releases across the end."""
    groups = {k:defaultdict(list) for k in KINDS.values()}
    for f in frames:
        if not START_NS<=f['wifi_admit_ns']<end:
            continue
        v = groups[KINDS[f['flow']%20]]
        for stage in ('encode','decode','submit','complete'):
            v[stage+'_wall_ms'].append((f[stage+'_end_ns']-f[stage+'_start_ns'])/MS)
            v[stage+'_cpu_ms'].append(f[stage+'_cpu_ns']/MS)
        v['codec_wall_ms'].append(v['encode_wall_ms'][-1]+v['decode_wall_ms'][-1])
        v['path_wall_ms'].append(v['submit_wall_ms'][-1]+v['complete_wall_ms'][-1])
        v['path_cpu_ms'].append(v['submit_cpu_ms'][-1]+v['complete_cpu_ms'][-1])
        v['after_submit_to_batch_wall_ms'].append((f['wifi_submit_monotonic_ns']-f['submit_end_ns'])/MS)
        v['after_decode_to_release_wall_ms'].append((f['release_monotonic_ns']-f['decode_end_ns'])/MS)
        v['after_complete_to_release_wall_ms'].append((f['release_monotonic_ns']-f['complete_end_ns'])/MS)
        v['admit_to_tcp_sim_ms'].append((f['wifi_rx_ns']-f['wifi_admit_ns'])/MS)
        v['admit_to_release_sim_ms'].append((f['release_sim_ns']-f['wifi_admit_ns'])/MS)
        v['rx_to_release_sim_ms'].append((f['release_sim_ns']-f['wifi_rx_ns'])/MS)
        for k in ('pending_submit','pending_release','outstanding_wifi'):
            v[k+'_frames'].append(f[k])
    all_frames = defaultdict(list)
    for group in groups.values():
        for k,samples in group.items():
            all_frames[k].extend(samples)
    return dict(groups,all_grids=all_frames)


def budgets(case,frames,end,proof):
    steps = step_load(frames,end)
    ticks = defaultdict(list)
    for step in steps:
        ticks['grid_operations'].append(step['encode']+step['decode'])
        for k in ('codec_wall','codec_cpu','path_wall','path_cpu'):
            ticks[k+'_ms'].append(step[k+'_ns']/MS)
    heavy = max(range(len(steps)),key=lambda i:steps[i]['path_wall_ns'])
    peak = steps[heavy]
    wall = sum(r['path_wall_ns'] for r in steps)
    cpu = sum(r['path_cpu_ns'] for r in steps)
    if (peak['path_wall_ns']!=proof['path_peak_wall_ns'] or cpu!=proof['path_cpu_ns']
            or wall!=proof['path_wall_ns'] or len(steps)!=proof['steps']):
        raise ValueError(f'{case}: timing summary disagrees with original gateway proof')
    with (case/'wifi/anchors.csv').open() as stream:
        anchors = csv.DictReader(stream)
        left,right = [next(int(r['monotonic_ns']) for r in anchors if int(r['sim_ns'])>=t)
                      for t in (START_NS,end)]
    # Hypothetical serialized service of only the timed work, at 1x, with no
    # initial backlog. This is not the gateway's measured end-to-end delay.
    debt = worst = 0
    for r in steps:
        debt = max(0,debt+r['path_wall_ns']-TICK)
        worst = max(worst,debt)
    return ticks,dict(host_elapsed_s=(right-left)/NS,simulation_s=(end-START_NS)/NS,
        path_cpu_ms=cpu/MS,path_wall_ms=wall/MS,path_cpu_one_core_fraction=cpu/(right-left),
        path_cpu_fraction_at_1x=cpu/(end-START_NS),steps=len(steps),
        active_steps=sum(n>0 for n in ticks['grid_operations']),
        peak_step_g=(START_NS+heavy*TICK)/NS,peak_step_encode=peak['encode'],peak_step_decode=peak['decode'],
        path_step_wall_over_10ms=sum(r['path_wall_ns']>TICK for r in steps),
        path_step_cpu_over_10ms=sum(r['path_cpu_ns']>TICK for r in steps),
        codec_step_wall_over_10ms=sum(r['codec_wall_ns']>TICK for r in steps),
        peak_step_100ms_fraction=peak['path_wall_ns']/1e8,estimated_peak_carry_ms_at_1x=worst/MS)


def mask_witnesses(frames,mask_rows,gaps,info):
    # The audited continuity proof requires the original sequence and forbids
    # any preflight or in-window omission. Only post-stop masks may be absent.
    by_robot = defaultdict(list)
    for f in frames:
        if f['flow']%20==10:
            by_robot[f"tb{f['receiver']}"].append(f)
    keys = ('bridge_age_sim_ms','take_age_sim_ms','permission_peak_sim_ms')
    for robot in ROBOTS:
        rows = [m for m in mask_rows if m['robot']==robot]
        peaks = {k:max((r[k] for r in rows if k in r),default=None) for k in keys}
        for r in rows:
            labels = [k for k in keys if k in r and (r[k]==peaks[k] or r[k]>800)]
            if 'take_ns' not in r:
                frame = by_robot[robot][r['sequence']-1]
                gaps.append(dict(info,**r,mr3=frame['sequence'],tcp_rx_ns=frame['wifi_rx_ns'],
                                 release_ns=frame['release_sim_ns']))
            if not labels:
                continue
            f = by_robot[robot][r['sequence']-1]
            yield dict(r,metrics=','.join(labels),mr3=f['sequence'],admit_ns=f['wifi_admit_ns'],
                tcp_rx_ns=f['wifi_rx_ns'],release_ns=f['release_sim_ns'],compressed=f['compressed'],
                encode_wall_ms=(f['encode_end_ns']-f['encode_start_ns'])/MS,
                decode_wall_ms=(f['decode_end_ns']-f['decode_start_ns'])/MS)
            for k in labels:
                peaks[k]=None


def measure(row,pooled,witnesses,gaps):
    case = ROOT/'local-runs'/row['task']/row['case']
    audit_path = case.parent/'audit'/f'{case.name}.json'
    qualified = row['outcome'] in VALID
    info = dict(identity(row),qualified=qualified,retest_of=row['retest_of'],error=row['error'])
    if not qualified and not audit_path.exists():
        # A terminated process may leave a closed trace but no final audit.
        # The original issuing status never changes on this diagnostics path.
        if not (case.parent/'post-exit'/case.name/'proof.json').is_file() or not (case/'t98-online.json').is_file():
            return info
        audit = None
        end = read(case/'t98-online.json')['bound_sim_ns']
    else:
        audit = read(audit_path)
        end = round(audit['actual_window']['end']*NS)
    pattern = rb'\{"sequence": \d+, "sender": \d, "receiver": \d, "flow": (?:[246][15]|[357][03]), [^{}]*\}'
    frames = [json.loads(m.group()) for m in re.finditer(pattern,raw(case/'ros-delay-queue.json'))]
    if qualified:
        comm = read(case.parent/'comm-audit'/f'{case.name}.json')
        if (comm['state']!='VERIFIED' or comm['session']!=int(row['session'])
                or comm['evidence']['light']['profile']!=row['profile'] or comm['tb_wifi']['mode']!=row['arm']):
            raise ValueError(f'{case}: timing order differs from the sealed record')
        proof = comm['evidence']['timing']
        if proof['timed_grid_admissions']!=comm['evidence']['compact']['checked_frames']:
            raise ValueError(f'{case}: active grid frame count mismatch')
    else:
        # A separate diagnostic, without upgrading the original failure.
        if not frames or any('complete_end_ns' not in f for f in frames):
            return info
        proof = verify(frames,end)
    groups = components(frames,end)
    if len(groups['all_grids']['encode_wall_ms'])!=proof['timed_grid_admissions']:
        raise ValueError(f'{case}: active grid frame count mismatch')
    ticks,summary = budgets(case,frames,end,proof)
    values,counts,mask_rows = service(case,audit,end,True)
    groups.update(step=ticks,service=values)
    if qualified:
        witnesses.extend(dict(identity(row),**w) for w in mask_witnesses(frames,mask_rows,gaps,identity(row)))
        for family,metrics in groups.items():
            for k,samples in metrics.items():
                pooled[row['profile'],row['arm'],family,k].extend(samples)
    result = dict(info,**summary,**counts,**flatten(values))
    result.update({'step_'+k:v for k,v in flatten(ticks).items()})
    result.update({'grid_'+k:v for k,v in flatten(groups['all_grids']).items()})
    return result


def aggregate(group,profile,arm):
    info = dict(profile=profile,arm=arm,windows=len(group))
    for key in ('host_elapsed_s','simulation_s','path_cpu_ms','path_wall_ms','steps','active_steps',
                'path_step_wall_over_10ms','path_step_cpu_over_10ms','codec_step_wall_over_10ms',
                'bridge_over_800ms','takes_over_800ms','permission_ticks_over_800ms',
                'stale_mask_events','gateway_gaps_over_300ms','bridge_without_take','different_header_stamps',
                'bridge_after_end','take_after_end','take_after_end_from_earlier_bridge','repeated_header_frames',
                'duplicate_take_callbacks','missing_take_before_end','missing_followed_same_tick',
                'missing_followed_by_take'):
        info[key] = sum(r[key] for r in group)
    info.update(path_cpu_one_core_fraction=info['path_cpu_ms']/1000/info['host_elapsed_s'],
                path_cpu_fraction_at_1x=info['path_cpu_ms']/1000/info['simulation_s'])
    peak = max(group,key=lambda r:r['step_path_wall_ms_maximum'])
    info.update(peak_task=peak['task'],peak_step_g=peak['peak_step_g'])
    for key in ('peak_step_100ms_fraction','estimated_peak_carry_ms_at_1x','armed_clock_peak_ms'):
        info[key]=max(r[key] for r in group)
    for key in ('grid_encode_wall_ms','grid_decode_wall_ms','step_path_wall_ms','step_path_cpu_ms',
                'step_codec_wall_ms','bridge_age_sim_ms','take_age_sim_ms','permission_age_sim_ms',
                'accept_local_sim_ms','accept_reply_sim_ms','decision_map_age_sim_ms','gateway_gap_wall_ms'):
        info[key+'_n']=sum(r.get(key+'_n',0) for r in group)
        info[key+'_maximum']=max((r[key+'_maximum'] for r in group if key+'_maximum' in r),default=None)
    return info


def summarize(source,output):
    pooled = defaultdict(list)
    windows,witnesses,gaps = [],[],[]
    for row in load(source):
        if row['outcome']!='pending':
            windows.append(measure(row,pooled,witnesses,gaps))
    valid = [r for r in windows if r['qualified']]
    groups = [(p,a) for p in ('compact','light') for a in ('good','load:240')]
    summary = [aggregate(group,p,a) for p,a in groups
               if (group:=[r for r in valid if r['profile']==p and r['arm']==a])]
    if valid:
        summary.append(aggregate(valid,'all','all'))
    lines = [dict(profile=p,arm=a,family=k,metric=m,**stats(data))
             for (p,a,k,m),data in sorted(pooled.items()) if data]
    for k,m in sorted({(k,m) for _,_,k,m in pooled}):
        data = [x for p,a in groups for x in pooled.get((p,a,k,m),())]
        if data:
            lines.append(dict(profile='all',arm='all',family=k,metric=m,**stats(data)))
    output.mkdir(exist_ok=True,parents=True)
    write(output/'timing-windows.csv',windows)
    write(output/'timing-distribution.csv',lines)
    write(output/'timing-peaks.csv',witnesses)
    write(output/'timing-gaps.csv',gaps)
    write(output/'timing-summary.csv',summary)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=RESULT)
    parser.add_argument('--prior',action='store_true')
    parser.add_argument('--source',type=Path,default=RESULT/'attempts.csv')
    args=parser.parse_args()
    if args.prior:
        history(args.output)
    else:
        summarize(args.source,args.output)
