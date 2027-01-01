"""Offline fault evidence for closed four-domain orders. No network or simulation.
From rosorin_sim_ws: python3 -B -m study.deploy05.fault_audit pause-w2 rf-brief
Times are absolute simulated ns (G), except durations explicitly in ms.
"""
from collections import Counter
import csv
import gzip
import json
import math
from pathlib import Path
import sys

from study.campaign03.encounter_audit import radio_report

ROOT = Path(__file__).resolve().parent
MS = 1_000_000
WINDOW = {'brief':120, 'isolate':800, 'blackout':800}
CARS = (1,2,3)


def read(path):
    return json.loads(path.read_text())


def rows(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def restart(out,trial):
    marker=out/'restart.json'
    info=dict(requested='restart',observed='no-replacement-observed',begin_ns=None,end_ns=None,
              exposure_matches_request=False,scheduled_stop_ns=trial['start']+12_000*MS)
    if not marker.exists():
        return info
    job=read(marker)
    begin,end=job['stopped'],job['restarted']
    report=read(out/'replacement2.log')
    exit_status=read(out/'exit.json').get('replacement2')
    with gzip.open(out/'maps.jsonl.gz','rt') as f:
        fresh=next(([t,m['stamp']] for t,i,m in map(json.loads,f)
                    if i==2 and end<=m['stamp']<=t<=trial['end']),None)
    info.update(observed='deskew-process-restart',begin_ns=begin,end_ns=end,
                duration_ms=(end-begin)/MS,process=job,replacement=report,
                replacement_exit=exit_status,first_post_restart_map_receipt_and_stamp=fresh,
                exposure_matches_request=bool(begin<end<=trial['end'] and job['old_pid']!=job['new_pid']
                                              and job['old_code']==0 and report['published']>0))
    return info


def spectrum(out, events, ledger, trial):
    worker=read(out/'wifi/worker.json')
    cfg=worker['config']
    fault=read(out/'order.json')['fault']
    changes=[]
    with (out/'wifi/trace.csv').open() as f:
        for line in f:
            if ',BurstLossDb,' in line:
                cols=line.strip().split(',')
                changes.append((int(cols[1]),float(cols[-1])))
    pauses=[(t,i) for t,i,k,*_ in events if k=='paused_tx']
    expected=cfg.get('affected',[])
    configured=[cfg.get('burst_start_ns'), cfg.get('burst_end_ns')]
    if changes:
        begin,loss=changes[0]
        end=next((t for t,db in changes if t>begin and db==0),None)
        method='rf-'+worker['argv'][1]
        profile='isolate' if fault=='compact' else fault
        matched=(profile in WINDOW and worker['argv'][1]==profile and not pauses and
                 end is not None and end-begin==WINDOW[profile]*MS and
                 [begin,end]==configured and loss==cfg['burst_loss_db'] and len(changes)==2)
    elif fault=='restart':
        return restart(out,trial)
    elif pauses:
        begin,i=pauses[0]
        end=min((sent for _,sent,_,_,src,dst,k,_ in ledger
                 if src==0 and dst==i and k=='heartbeat' and sent>pauses[-1][0]),default=None)
        expected=[i]
        method='application-pause'
        matched=(fault=='pause' and len(pauses)==2 and all(k==2 for _,k in pauses)
                 and end is not None and not any((r[1],r[5]) in pauses for r in ledger if r[6]=='heartbeat'))
    elif fault=='repeat':
        sends=[e for e in events if e[2]=='repeat_goal']
        proof=[]
        for t,i,_,seq in sends:
            accepted=[e[0] for e in events if e[1]==i and e[2]=='goal' and e[3]['seq']==seq]
            for frame,sent,tcp,app,src,dst,k,n in ledger:
                if (sent,src,dst,k,n)==(t,0,i,'goal',seq):
                    proof.append(dict(id=frame,car=i,seq=seq,sent_ns=t,tcp_ns=tcp,received_ns=app,
                                      original_goal_events=accepted,
                                      refused=any(e[:4]==[app,i,'refused',seq] for e in events)))
        begin=sends[0][0] if sends else None
        end=proof[0]['received_ns'] if proof else None
        return dict(requested=fault,observed='application-repeat',begin_ns=begin,end_ns=end,
                    exposure_matches_request=bool(len(sends)==len(proof)==1),proof=proof,
                    refused_once=bool(len(proof)==1 and proof[0]['refused'] and
                                      len(proof[0]['original_goal_events'])==1 and
                                      proof[0]['original_goal_events'][0]<begin))
    else:
        return dict(requested=fault,observed='no-exposure-recorded',begin_ns=None,end_ns=None,
                    exposure_matches_request=False,configured_rf_ns=configured,burst_events_ns_db=[],
                    worker=worker['argv'][:2],configured_links=expected,
                    ended_before_requested_start=bool(configured[0] and trial['end']<configured[0]))
    return dict(requested=fault, observed=method, exposure_matches_request=matched,
                worker=worker['argv'][:2], configured_links=expected, configured_rf_ns=configured,
                burst_events_ns_db=changes, paused_tx=pauses, begin_ns=begin, end_ns=end,
                duration_ms=None if end is None else (end-begin)/MS,
                active_exposure_ms=max(0,min(end or trial['end'],trial['end'])-max(begin,trial['start']))/MS)


def receipts(out, ledger, apps):
    # Independently join native TCP, gateway, and per-process application timestamps.
    radio=radio_report(out)
    handoff=rows(out/'handoff.jsonl')
    port={r[0]:r for r in handoff}
    actual=Counter((i,idx,t) for i,app in apps.items() for idx,t in app['seen'])
    bad=[]
    drain_early=[]
    for idx,src_time,tcp,app,src,dst,k,seq in ledger:
        raw=port.pop(idx,None)
        skipped=k.startswith(('unapplied_','drain_'))
        if k.startswith('drain_') and app<tcp:
            drain_early.append([idx,tcp-app])
        if (not raw or raw[:3]!=[idx,src_time,tcp] or raw[4:]!=[src,dst,k.removeprefix('unapplied_'),seq]
                or src_time>tcp or (not skipped and not tcp<=raw[3]<=app) or
                (app!=raw[3] if skipped else actual.pop((dst,idx,app),0)!=1)):
            bad.append(idx)
    radio.update(handoff_count=len(handoff),mismatched_handoffs=bad,drain_clock_before_rx_ns=drain_early,
                 applications_matched=not bad and not actual and not port and len(handoff)==len(ledger))
    return radio


def response(samples, begin, first_release, observed_release, end):
    """Assess an uninterrupted 100 ms of low physical linear and angular motion.
    The release command can take effect before the application sees gate status.
    End the stop window at accepted command receipt, never at a later stop.
    """
    limit=first_release if first_release is not None else end
    before=[v for t,v in samples if begin-200*MS<=t<begin]
    window=[(t,v) for t,v in samples if begin<=t<limit]
    start=done=None
    for (a,p),(b,q) in zip(window,window[1:]):
        if (0<b-a<=60*MS and max(p[3],q[3])<=.015 and
                abs(math.remainder(q[2]-p[2],math.tau))*1e9/(b-a)<=.10):
            if start is None:
                start=a
            if b-start>=100*MS:
                done=b
                break
        else:
            start=None
    tail=[v[3] for t,v in window if done is not None and t>=done]
    recovery=[(t,p[3]) for t,p in samples if observed_release is not None and
              observed_release<=t<min(end,observed_release+2_000*MS)]
    return dict(pre_hold_peak_mps=max((p[3] for p in before),default=None),
                first_hold_speed_mps=window[0][1][3] if window else None,
                stop_proved_ns=done,stop_after_ms=(done-begin)/MS if done else None,
                max_stopped_mps=max(tail,default=None), max_hold_sample_gap_ms=max(
                    (b-a for a,b in zip([begin]+[t for t,_ in window],[t for t,_ in window]+[limit])),default=0)/MS,
                first_motion_after_release_ns=next((t for t,v in recovery if v>=.05),None),
                peak_2s_after_release_mps=max((v for _,v in recovery),default=None))


def car_audit(i,trial,exposure,events,ledger,physical,handoff):
    start,end=trial['start'],trial['end']
    car=trial['cars'][str(i)]
    ev=[e for e in events if e[1]==i]
    hb=[r for r in ledger if r[4:7]==[0,i,'heartbeat'] and start<=r[3]<=end]
    def trace(row):
        if not row:
            return None
        idx,sent,tcp,app=row[:4]
        handed=handoff.get(idx)
        return dict(id=idx,sent_ns=sent,tcp_ns=tcp,handoff_ns=handed,application_ns=app,
                    source_to_tcp_ms=(tcp-sent)/MS,
                    tcp_to_handoff_ms=(handed-tcp)/MS if handed else None,
                    handoff_to_application_ms=(app-handed)/MS if handed else None)
    rf_start,rf_end=exposure['begin_ns'],exposure['end_ns']
    latest=lambda t:next((r for r in reversed(hb) if r[3]<=t),None)
    # Max age at actual receipt vs maximum age reached while awaiting a new frame.
    ages=[(r[3]-r[1])/MS for r in hb]
    gaps=[(b[3]-a[3])/MS for a,b in zip(hb,hb[1:])]
    waiting=[(b[3]-a[1])/MS for a,b in zip(hb,hb[1:])]
    if hb:
        waiting.append((end-hb[-1][1])/MS)
    samples=sorted({t:poses[i-1] for t,poses in physical}.items())
    holds=[]
    for observed,_,kind,*args in ev:
        if kind!='hold':
            continue
        seq,epoch=args
        release=next((e[0] for e in ev if e[2]=='released' and e[0]>observed),None)
        grants=[e for e in ev if e[2]=='authorize' and e[3:5]==[seq,epoch]]
        commands=[e for e in ev if e[2]=='release_received' and e[3:5]==[seq,epoch]]
        accepted=[e[0] for e in commands if e[5]]
        issued=[r for r in ledger if r[4:]==[0,i,'resume',seq] and r[1] in {g[0] for g in grants}]
        proofs=[dict(id=r[0],sent_ns=r[1],tcp_ns=r[2],application_ns=r[3],map_ns=g[5])
                for r in issued for g in grants if g[0]==r[1] and r[3] in accepted and
                epoch<g[5]<=g[0] and 0<=r[3]-r[1]<150*MS and release is not None and r[3]<=release]
        prior=latest(epoch)
        holds.append(dict(seq=seq,hold_epoch_ns=epoch,hold_observed_ns=observed,
                 delay_after_exposure_ms=(epoch-rf_start)/MS if rf_start else None,
                 prior_heartbeat=trace(prior),
                 apparent_heartbeat_age_ms=(epoch-prior[1])/MS if prior else None,
                 authorizations=grants,release_receipts=commands,release_observed_ns=release,
                 authorized_receipt_proofs=proofs,
                 **response(samples,epoch,min(accepted,default=None),release,end)))
    drive=car['drive']
    after=[v[3] for t,v in samples if rf_end and rf_end<=t<=end]
    return dict(heartbeats=len(hb),max_receive_age_ms=max(ages,default=None),
                max_receive_gap_ms=max(gaps,default=None),max_waiting_age_ms=max(waiting,default=None),
                peak_receive_trace=trace(max(hb,key=lambda r:r[3]-r[1],default=None)),
                last_before_onset=trace(latest(rf_start)) if rf_start else None,
                first_fresh_after_end=trace(next((r for r in hb if rf_end and r[1]>=rf_end),None)),
                last_before_trip=trace(latest(car['when'])) if car['when'] else None,
                next_after_trip=trace(next((r for r in hb if car['when'] and r[3]>car['when']),None)),
                native_downlink_during_exposure=sum(r[4]==0 and r[5]==i and
                    rf_start<=r[2]<(rf_end or end) for r in ledger) if rf_start else None,
                holds=holds,trip=car['fault'],trip_ns=car['when'],
                post_exposure_peak_mps=max(after,default=None),
                incident_actions=[e for e in ev if e[2]=='degraded'],
                trip_report_ns=next((e[0] for e in ev if e[2]=='local_trip'),None),
                final_latched=bool(drive and drive[14]),final_wheel_stop=bool(drive and max(map(abs,drive[5:13]))<.01),
                contacts=len(car['contacts']),contact_frames=car['frames'])


def measure(out):
    out=Path(out)
    marker=out.with_suffix('.exit')
    if not marker.is_file():
        raise ValueError(f'{out.name} has no process exit record')
    trial=read(out/'trial.json')
    apps={i:read(out/f'app{i}.json') for i in range(4)}
    events=sorted((e for a in apps.values() for e in a['events']),key=lambda e:e[0])
    ledger=rows(out/'deliveries.jsonl')
    pose=read(out/'physical.json')
    spectrum_info=spectrum(out,events,ledger,trial)
    radio=receipts(out,ledger,apps)
    handoff={r[0]:r[3] for r in rows(out/'handoff.jsonl')}
    cars={str(i):car_audit(i,trial,spectrum_info,events,ledger,pose,handoff) for i in CARS}
    holds=[h for c in cars.values() for h in c['holds']]
    released=[h for h in holds if h['release_observed_ns'] is not None]
    result=dict(run=out.name,reason=trial['reason'],start_ns=trial['start'],end_ns=trial['end'],
                process_code=read(marker)['code'],subprocesses=read(out/'exit.json'),
                exposure=spectrum_info,radio=radio,cars=cars,unapplied=trial['unapplied'],
                hold_count=len(holds),released_count=len(released),
                authorized_releases=sum(bool(h['authorized_receipt_proofs']) for h in released),
                all_stop_latched=all(c['final_latched'] and c['final_wheel_stop'] for c in cars.values()),
                heartbeat_trips=[k for k,c in cars.items() if c['trip']=='heartbeat'])
    (out/'fault-audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    for name in sys.argv[1:]:
        result=measure(ROOT/name)
        print(name,result['reason'],result['exposure'],result['hold_count'],result['released_count'],
              result['authorized_releases'],result['radio']['applications_matched'])
