"""Offline ROSOrin Light comparison, run as python3 -B -m study.radio_results.

Full windows in results.csv. In pairs.csv task outcomes keep their own windows,
while common_* uses [G20, earlier stop) for both radios. Deltas are load minus
good. Channel 0 is excluded. The MAC denominator counts AP + robot data MPDU
attempts, not competitor transmissions. A MAC drop is not an application loss.
"""
import csv
import fcntl
import json
from pathlib import Path
import re
import subprocess
import sys


HERE = Path(__file__).resolve().parent
from .radio import OUT, attempts
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO as ROOT
sys.path.insert(0, str(ROOT))
from tools.tb_comm import metrics
from tools.tb_comm.summarize import classify, VALID
from tools.tb_hold.wireless import network
from tools.tb_rate.budget import NS, write
from tools.tb_rate.report import dispatch, excluded, rate_status, read, summarize, timing


def local_control(log):
    text = log.read_text(errors='replace')
    actions = text.count('.controller_server]: Received a goal, begin computing control effort.')
    times = re.findall(r'Nav2 timing cycles=(\d+) missed=(\d+) host_late=(\d+) max_gap_ns=(\d+) max_work_us=(\d+)', text)
    out = dict(controller_warnings=text.count('.controller_server]: Control loop missed its desired rate'),
               control_actions=actions, reported_actions=len(times), timing_complete=bool(times) and actions==len(times))
    if times:
        cycles, missed, slow, gap, work = zip(*(map(int, line) for line in times))
        out.update(control_cycles=sum(cycles), control_missed=sum(missed), work_ge_50ms=sum(slow),
                   max_control_gap_sim_ms=max(gap)/1e6, max_control_work_host_ms=max(work)/1000)
    return out


def radio(case, end, evidence=None):
    link = network(case, end, False, evidence)
    out = {k:link[k] for k in ('tcp_frames','mac_attempts','mac_retries','mac_retry_fraction',
                               'mac_drops','tcp_retx','competitor_attempts')}
    out.update(tcp_p95_ms=link['p95_s']*1000, jitter_ms=link['jitter_s']*1000,
               worst_car_gap_ms=link['worst_car_gap_s']*1000)
    if evidence is not None:
        out.update(admitted=evidence['admitted_in_window'],
                   tcp_cross_end=evidence['admitted_in_window']-link['tcp_frames'],
                   release_p95_ms=evidence['admit_to_release_s']['p95']*1000,
                   wire_mr3_bytes=evidence['compact']['wire_mr3_bytes'])
    return out


def closed(task, spec, journal):
    last = journal[-1]
    exit_row, = (e for e in journal if e['state']=='HOST_EXITED')
    progress = read(task/'progress.jsonl')
    if last['state']=='UNQUALIFIED_PRESERVED':
        return excluded(task, dict(spec,period_ms=1000), exit_row, last, progress)[0]
    name, session = spec['case'], int(spec['session'])
    case = task/name
    plan = read(task/'plan.json')
    slot, = plan['slots']
    wifi = plan['tb_wifi']
    if (plan['task']!=task.name or plan['rosorin']['robot']!='ROSOrin_Mecanum'
            or not name==slot['identity']==last['slot']==exit_row['slot']
            or not slot['session']==wifi['session']==session
            or not slot['physics_seed']==wifi['seed']==int(spec['seed'])
            or not plan['decision_period_s']==slot['decision_period_s']==1
            or not plan['tb_rate']['period_ns']==plan['tb_rate']['goal_ttl_ns']==NS
            or wifi['mode']!=spec['arm'] or wifi['load_mbps']!={'good':0,'load:240':240}[spec['arm']]
            or wifi['manual_loss'] or wifi['manual_delay_s'] or plan['tb_light']['profile']!='light'):
        raise ValueError(f'{task.name}: schedule, platform, radio or period mismatch')
    proof = read(task/'post-exit'/name/'proof.json')
    if not all(proof.get(k) for k in ('all_owners_writers_gone','copy_complete',
                                      'original_safe_stop','owned_requests_closed')):
        raise ValueError(f'{task.name}: missing closure proof')
    audit = read(task/'audit'/f'{name}.json')
    comm = read(task/'comm-audit'/f'{name}.json')
    gate = read(case/'controller/startup_gate.json')
    coordinator = read(task/f'{name}.time-control/coordinator.json')
    final = coordinator.get('final',{})
    ports = read(case/'robot-ports.json')
    if (any(e and (e['session']!=session or e['case']!=name) for e in (audit,comm))
            or progress and (progress['session']!=session or progress['identity']!=name)
            or ports and ports['session_id']!=session or final and final['session_id']!=session
            or gate and gate['contract']['decision_period_ns']!=NS):
        raise ValueError(f'{task.name}: evidence belongs to a different order')
    state = progress.get('state',last['state'])
    details = metrics.measure(case,qualified=state=='AUDITED' and comm.get('state')=='VERIFIED')
    outcome = classify(audit,details)
    valid = outcome in VALID
    contact = audit.get('contact',{})
    exits = [f"{f['executable']} exit {f['exit_code']}" for f in audit.get('launch_child_failures',[])]
    exits += [f'{k} exit {v}' for k,v in read(task/f'{name}.host-exit.json').get('controlled_time',{}).get('exits',{}).items() if v]
    if exit_row['observer_returncode']:
        exits.append(f"observer exit {exit_row['observer_returncode']}")
    errors = [last.get('error'),details.get('run_error'),details.get('hazard'),comm.get('error'),
              proof.get('original_gateway_failure'),*exits]
    errors.extend(audit.get('gateway',{}).get('continuity',{}).get('errors',[]))
    failure_log = task/f'{name}.audit.log'
    if not audit and failure_log.is_file():
        errors.extend(failure_log.read_text().splitlines()[-1:])
    faults = [f"{robot}:{p['motion']['fault']}" for robot,p in ports.get('robots',{}).items() if p['motion']['fault']]
    row = dict(spec,execution_state=last['state'],state=state,communication=comm.get('state'),
               outcome=outcome,qualified=valid,started=details.get('autonomy_started'),
               end_reason=details.get('end_reason'),error=' | '.join(str(e) for e in errors if e),
               exit_error=' | '.join(exits),review_reason=progress.get('reason'),
               clock_fault=final.get('failure'),gate_fault=gate.get('failure'),motion_faults=' | '.join(faults),
               pacing_pass=(proof.get('pacing') or {}).get('pass_'),positive_contact=audit.get('positive_contact'),
               ros_qualified=contact.get('ros_qualified'),native_qualified=contact.get('native_qualified'))
    window = proof.get('actual_window')
    end = round(window['end']*NS) if window else None
    attempts = [e for e in gate.get('events',[]) if e['kind']=='decision_attempt']
    allocations,goals = dispatch(case,ports)
    slots = timing(attempts,allocations,coordinator,NS,end)
    row.update(summarize(slots,goals,allocations,end,NS,ports))
    if (case/'launch.log').is_file():
        row.update(local_control(case/'launch.log'))
    if valid:
        if (comm['tb_wifi']!=wifi or comm['evidence']['light']['profile']!='light'
                or not row['pacing_pass'] or not proof['decision_boundary_barrier']['pass_']
                or exit_row['returncode']!=0 or audit['fixed_seeds']['physics_seed']!=wifi['seed']
                or not row['applied']==audit['totals']['decisions']==len(slots)
                or {g['uuid'] for g in goals}!=set(audit['actions'])
                or any(s['slot_g']!=s['entry_g'] or round(d['g']*NS)!=round(s['slot_g']*NS)
                       for s,d in zip(slots,audit['decisions'],strict=True))):
            raise ValueError(f'{task.name}: conflicting original audit or decision evidence')
        row['expected_next'] = sum(a['planned_sim_ns']+NS<=end and a['planned_sim_ns']+NS<140*NS for a in attempts)
        coverage = audit['coverage']
        hit = coverage['t98']
        row.update(end_g=end/NS,T95_s=coverage['T95_s'],T98_s=coverage['T98_s'],
                   restricted_T98_s=coverage['T98_s'] if hit else 120.,
                   coverage=hit['coverage'] if hit else float(subprocess.check_output(
                       ['./ros.sh','python3','-B','-m','study.paired_results','--coverage',task.name],
                       cwd=HERE.parent,text=True)), motion_m=audit['totals']['motion_m'])
        row.update({k:details[k] for k in ('map_age_mean_s','map_age_max_s','deferred_decisions')})
        row.update(radio(case,row['end_g'],comm['evidence']))
    row['rate_status'] = rate_status(row)
    row['timely'] = valid and row['rate_status']=='within_budget'
    return row


def result_for(spec):
    task = ROOT/'local-runs'/spec['task']
    pending = dict(spec,outcome='pending')
    if not (task/'batch.lock').is_file():
        return pending
    with (task/'batch.lock').open() as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_SH|fcntl.LOCK_NB)
        except BlockingIOError:
            return dict(spec,outcome='busy')
        path = task/'execution.jsonl'
        if not path.is_file() or not path.stat().st_size:
            return pending
        journal = list(map(json.loads,path.read_text().splitlines()))
        final = journal[-1]
        if final['state'] not in ('STOPPED_WITH_CLOSURE','QUALIFIED_WINDOW','UNQUALIFIED_PRESERVED'):
            return dict(spec,outcome='incomplete',execution_state=final['state'],error=final.get('error'))
        return closed(task,spec,journal)


def pairs(rows):
    blocks = {}
    for row in rows:
        block = blocks.setdefault((row['case'],row['seed']),{})
        if row['arm'] in block:
            raise ValueError(f"Duplicate arm for {row['task']}")
        block[row['arm']] = row
    for (case,seed),block in blocks.items():
        a,b = block['good'],block['load:240']
        ok = bool(a.get('qualified') and b.get('qualified'))
        pair = dict(case=case,seed=seed,qualified_pair=ok,timely_pair=ok and a['timely'] and b['timely'],
                    hit_pair=ok and a['outcome']==b['outcome']=='reached')
        for k in ('task','outcome','rate_status','T95_s','T98_s','restricted_T98_s','coverage','motion_m','map_age_mean_s'):
            pair['good_'+k],pair['load_'+k] = a.get(k),b.get(k)
            if ok and isinstance(a.get(k),(float,int)) and b.get(k) is not None:
                pair['delta_'+k] = b[k]-a[k]
        if ok:
            end = min(a['end_g'],b['end_g'])
            pair['common_window_s'] = end-20
            good,load = (radio(ROOT/'local-runs'/r['task']/case,end) for r in (a,b))
            for k in good:
                pair['common_good_'+k] = good[k]
                pair['common_load_'+k] = load[k]
                pair['common_delta_'+k] = load[k]-good[k]
        yield pair


def air_pairs(rows):
    """Original attempts only. Use the same observed time at risk even for early stops.

    No failed exploration result is admitted by this independent radio comparison.
    """
    with (OUT/'isolation.csv').open() as stream:
        evidence = {r['task']: r for r in csv.DictReader(stream)}
    for row in rows:
        result = dict(case=row['case'],seed=row['seed'],qualified_pair=row['qualified_pair'])
        samples = {}
        for arm in ('good','load'):
            name = result[arm+'_task'] = row[arm+'_task']
            task = ROOT/'local-runs'/name
            case = task/row['case']
            proof = read(task/'post-exit'/case.name/'proof.json')
            status = evidence[name]
            native = read(case/'wifi/summary.json')
            if not (status.get('matched_up') and proof.get('copy_complete') and
                    proof.get('actual_window') and native.get('clean') and
                    native['mode']==status['arm'] and native['seed']==int(row['seed'])
                    and native['session']==int(status['session'])):
                break
            samples[arm] = case,proof['actual_window']['end']
        if len(samples)==2:
            end = min(stop for case,stop in samples.values())
            if end>20:
                result['common_window_s'] = end-20
                for arm,(case,_) in samples.items():
                    result.update({arm+'_'+k:v for k,v in radio(case,end).items()})
        yield result


if __name__=='__main__':
    rows = [result_for(spec) for spec in attempts()]
    write(OUT/'results.csv',rows)
    initial = {r['task']:r for r in rows if not r.get('retry_of')}
    primary = list(pairs(initial.values()))
    write(OUT/'pairs.csv',primary)
    if '--air' in sys.argv:
        write(OUT/'air_pairs.csv',list(air_pairs(primary)))
    for r in rows:
        key = r.get('retry_of')
        if key and not initial[key].get('qualified') and r.get('qualified'):
            initial[key] = r
    write(OUT/'pairs_with_retests.csv',list(pairs(initial.values())))
