"""Read named, closed Light/good rate trials, including failed attempts.

G is simulated time. The C91 executor does not spin its own clock while
allocating. Compare the return's host-monotonic time with R92 /clock and
with the independent physical ACK. A stop that precedes the next slot
censors that comparison. A callback's nominal host budget is independent
of clock stalls. Neither measure changes the original engineering verdict.
"""
from bisect import bisect_right
import argparse
import csv
import fcntl
import json
from math import ceil

from tools.tb_comm.summarize import classify, VALID
from tools.tb_hold.decision_timing import events
from tools.tb_wifi.radio import TICK
from .budget import NS, OUT, ROOT, write


def read(path):
    return json.loads(path.read_bytes()) if path.is_file() else {}


def timing(attempts, allocations, coordinator, period, end):
    clocks, arrivals, ack = [], {}, {}
    for r in coordinator.get('records',[]):
        if r[0]=='actual_clock':
            clocks.append((r[1],r[3]))
            arrivals.setdefault(r[3],r[1])
        if r[0]=='post_physics_ACK' and r[3]:
            ack[r[5]] = r[1]
    stamps = [t for t,g in clocks]
    token_ns = coordinator.get('final',{}).get('token_wall_period_ns')
    budget = token_ns*(period//TICK) if token_ns else None
    rows = []
    for i,a in enumerate(attempts,1):
        g,start = a['planned_sim_ns'],a['monotonic_ns']
        finish = a.get('callback_return_monotonic_ns')
        allocation = allocations.get(g,{})
        row = dict(slot=i,slot_g=g/NS,entry_g=a['actual_sim_ns']/NS,attempted=a['attempted'],
                   state=allocation.get('state'),decision_id=allocation.get('decision_id'),
                   allocation_host_s=allocation.get('allocation_wall_s'),entry_host_ns=start,
                   return_host_ns=finish,host_budget_s=budget/NS if budget else None)
        if 'choices' in allocation:
            row.update(selected=sum(c>=0 for c in allocation['choices']),
                       keep=allocation['choices'].count(-1),wait=allocation['choices'].count(-2))
        rows.append(row)
        if finish is None:
            continue
        row['callback_host_s'] = (finish-start)/NS
        if budget:
            row['budget_fraction'] = (finish-start)/budget
            row['host_overrun'] = finish-start>=budget
        j = bisect_right(stamps,finish)
        if 0<j<len(stamps):
            row['return_g'] = clocks[j-1][1]/NS
        # G140 is the permission cutoff, never another allocation slot.
        if end is not None and g+period<=end and g+period<140*NS:
            for label,table in (('clock',arrivals),('ack',ack)):
                deadline = table.get(g+period)
                if deadline is not None:
                    row[label+'_margin_host_s'] = (deadline-finish)/NS
                    row['late_'+label] = finish>=deadline
    return rows


def dispatch(case,ports):
    """Only car motion acceptance grants permission. A C91 reply is separate."""
    goals,allocations,choices = {},{},{}
    if (case/'controller/allocation-events.jsonl').is_file():
        for _,e in events(case,{'gz01_allocation_wall','rl_joint_action',
                                'rl_actual_nav2_goal_request','rl_actual_nav2_goal_response',
                                'rl_actual_nav2_goal_result'}):
            if e['kind']=='gz01_allocation_wall':
                allocations[round(e['allocation_start_sim']*NS)] = e
            elif e['kind']=='rl_joint_action':
                choices[e['decision_id']] = e['choices']
            elif e['kind']=='rl_actual_nav2_goal_request':
                uid = e['request_uuid']
                goals[uid] = dict(uuid=uid,robot=e['robot'],token=e['token'],decision_id=e['decision_id'],
                                  request_g=e['sim'],goal_g=e['actual_goal_stamp'])
            elif e['kind']=='rl_actual_nav2_goal_response':
                goals[e['request_uuid']].update(response_g=e['sim'],reply_accepted=e['accepted'])
            else:
                goals[e['request_uuid']].update(terminal_g=e['sim'],status=e['raw_status'])
    for robot,port in ports.get('robots',{}).items():
        for call in port['action_calls']:
            if not call['service'].endswith('/send_goal'):
                continue
            uid = call['uuid']
            goal = goals.setdefault(uid,dict(uuid=uid,robot=robot))
            if goal['robot']!=robot:
                raise ValueError(f'{case}: inconsistent UUID owner')
            goal['port_refusal'] = bool(call.get('port_refusal'))
            if not goal['port_refusal']:
                goal['nav2_accepted'] = call['accepted']
            elif 'port_now_ns' in call and call['port_now_ns'] is not None:
                stamp,now = call['goal_ns'],call['port_now_ns']
                goal.update(port_g=now/NS,age_s=(now-stamp)/NS,other_guard=bool(
                    call['owner'] or call['closed'] or call['halted'] or stamp<=call['last_goal']
                    or not 20*NS<=stamp<140*NS or stamp>now+TICK or not 20*NS<=now<140*NS))
        for e in port['motion']['events']:
            if e['kind']=='pending':
                uid = e['uuid']
                goal = goals.setdefault(uid,dict(uuid=uid,robot=robot))
                goal.update(port_g=e['sim_ns']/NS,age_s=(e['sim_ns']-e['goal_ns'])/NS,
                            goal_g=e['goal_ns']/NS)
            elif e['kind']=='accepted':
                goal = goals[e['uuid']]
                goal.update(accepted_g=e['sim_ns']/NS,
                            accept_age_s=(e['sim_ns']-round(goal['goal_g']*NS))/NS)
            elif e['kind']=='halt' and e.get('reason')=='late_goal_acceptance':
                goals[e['uuid']]['late_accept_g'] = e['sim_ns']/NS
    for a in allocations.values():
        if a['state']=='applied':
            a['choices'] = choices[a['decision_id']]
    return allocations,list(goals.values())


def summarize(slots,goals,allocations,end,period,ports):
    applied = [a for a in allocations.values() if a['state']=='applied']
    choices = [c for a in applied for c in a['choices']]
    accepted = [g for g in goals if 'accepted_g' in g]
    refused = [g for g in goals if g.get('port_refusal')]
    for goal in refused:
        if 'age_s' in goal:
            goal['ttl_only'] = round(goal['age_s']*NS)>=period and not goal['other_guard']
    out = dict(attempts=len(slots),returned=sum(s['return_host_ns'] is not None for s in slots),
               applied=len(applied),selected=sum(c>=0 for c in choices),keep=choices.count(-1),
               wait=choices.count(-2),requests=sum('request_g' in g for g in goals),
               reply_accepted=sum(g.get('reply_accepted') is True for g in goals))
    if ports:
        out.update(accepted=len(accepted),port_refused=len(refused),
                   ttl_refused=sum(g.get('ttl_only') is True for g in refused),
                   late_acceptance=sum('late_accept_g' in g for g in goals),
                   nav2_rejected=sum(g.get('nav2_accepted') is False for g in goals))
    if end and end>20*NS:
        seconds=(end-20*NS)/NS
        out['window_s']=seconds
        # Require only pre-stop slots. The original audit admits a slot exactly
        # on a T98 stop if and only if there is an actual boundary ACK.
        out['required_slots']=len(range(20*NS+period,min(end,140*NS),period))
        out['required_applied']=sum(round(a['allocation_start_sim']*NS)<end for a in applied)
        if out['required_slots']:
            out['applied_fraction']=out['required_applied']/out['required_slots']
        out['team_decision_hz']=sum(round(a['allocation_start_sim']*NS)<=end for a in applied)/seconds
        requests = [g for g in goals if 'request_g' in g and round(g['request_g']*NS)<=end]
        out['dispatch_slots']=len({g['decision_id'] for g in requests})
        out['dispatch_hz']=out['dispatch_slots']/seconds
        out['request_hz']=len(requests)/seconds
        if ports:
            out['accepted_hz']=sum(round(g['accepted_g']*NS)<=end for g in accepted)/seconds
    for field in ('host_overrun','late_clock','late_ack'):
        seen = [s[field] for s in slots if field in s]
        out[field+'_n'] = len(seen)
        out[field] = sum(seen) if seen else None
        out[field+'_fraction'] = sum(seen)/len(seen) if seen else None
    for field,rows in [('callback_host_s',slots),('budget_fraction',slots),('accept_age_s',accepted)]:
        vals = sorted(r[field] for r in rows if field in r)
        if vals:
            for suffix,p in [('p50',.5),('p95',.95),('max',1)]:
                out[field+'_'+suffix]=vals[ceil(p*len(vals))-1]
    return out


def rate_status(row):
    # A robot stop can precede an independent watchdog during shutdown.
    # Earlier refusal counts are not a substitute for the stop cause.
    if row.get('late_acceptance') and 'motion stopped: late_goal_acceptance' in row['error']:
        return 'late_goal_acceptance'
    if row.get('gate_fault') or row.get('clock_fault')=='fixed_attempt_entry_ACK_wall_timeout':
        return 'slot_gate'
    if row.get('clock_fault'):
        return 'clock_failure'
    if row.get('ttl_refused') or 'late_goal_acceptance' in row['motion_faults']:
        return 'goal_deadline'
    if row.get('port_refused'):
        return 'port_refusal'
    if row['outcome']=='protection':
        return 'protection'
    if row['pacing_pass'] is False:
        return 'pacing_failure'
    if not row['qualified']:
        if not row['started']:
            return 'startup_failure'
        if row['exit_error']:
            return 'exit_failure'
        return 'engineering_failure'
    if row['host_overrun'] or row['late_clock'] or row['late_ack']:
        return 'qualified_overrun'
    if not row['applied'] or row['applied']!=row['host_overrun_n'] or (
            row['late_clock_n']!=row['expected_next'] or row['late_ack_n']!=row['expected_next']):
        return 'timing_incomplete'
    return 'within_budget'


def clock_fault(row,slots,coordinator):
    """The /clock and barrier waits start at different host instants."""
    final = coordinator['final']
    clock = None
    for e in coordinator['records']:
        if e[0]=='actual_clock':
            clock=e
        if e[0]=='independent_progress_wall_failure' and e[3]==row['clock_fault']:
            failed=e[1]
            if clock:
                row.update(last_clock_g=clock[3]/NS,timeout_clock_gap_host_s=(failed-clock[1])/NS)
            waiting=final['attempt_entry_barrier_wait_monotonic_ns']
            if waiting is not None:
                row.update(timeout_slot_g=final['attempt_entry_barrier']['next_slot_ns']/NS,
                           timeout_wait_host_s=(failed-waiting)/NS)
            for slot in slots:
                slot['entered_after_fault']=slot['entry_host_ns']>=failed
                if slot['return_host_ns'] is not None:
                    slot['returned_after_fault']=slot['return_host_ns']>=failed
            row.update(entered_after_fault=sum(s['entered_after_fault'] for s in slots),
                       returned_after_fault=sum(s.get('returned_after_fault',False) for s in slots))
            return


def excluded(task,schedule,exit_row,last,progress):
    """Only outer receipts are allowed. No run file, ledger or evaluation."""
    if not schedule or schedule['task']!=task.name or schedule['case']!=last['slot']:
        raise ValueError(f'{task}: missing matching schedule for excluded run')
    session = int(schedule['session'])
    if progress and (progress['state']!='REVIEWED_SKIP' or progress['session']!=session
                     or progress['identity']!=last['slot'] or progress['original_state']!=last['state']):
        raise ValueError(f'{task}: review does not match the original execution')
    host = read(task/f"{last['slot']}.host-exit.json")
    final = host.get('controlled_time',{}).get('coordinator_final') or {}
    if final and final['session_id']!=session:
        raise ValueError(f'{task}: different outer clock session')
    period = int(schedule['period_ms'])/1000
    return dict(schedule,period_s=period,nominal_hz=1/period,qualified=False,
                state=progress.get('state',last['state']),execution_state=last['state'],
                outcome='engineering_error',rate_status='closure_missing',evidence='outer_only',
                host_exit=exit_row['returncode'],clock_fault=final.get('failure'),
                error=last.get('error'),review_reason=progress.get('reason')),[],[]


def inspect(task,schedule=None):
    with (task/'execution.jsonl').open() as stream:
        journal = list(map(json.loads,stream))
    exit_row, = (e for e in journal if e['state']=='HOST_EXITED')
    last = journal[-1]
    if (last['state'] not in ('UNQUALIFIED_PRESERVED','QUALIFIED_WINDOW','STOPPED_WITH_CLOSURE')
            or exit_row['slot']!=last['slot']):
        raise ValueError(f'{task}: absent final execution record')
    progress = read(task/'progress.jsonl')
    if last['state']=='UNQUALIFIED_PRESERVED':
        return excluded(task,schedule,exit_row,last,progress)
    if progress.get('state')=='REVIEWED_SKIP' and progress['original_state']!=last['state']:
        raise ValueError(f'{task}: review differs from original closure')
    proof = read(task/'post-exit'/last['slot']/'proof.json')
    if not all(proof.get(k) for k in ('all_owners_writers_gone','copy_complete',
                                      'original_safe_stop','owned_requests_closed')):
        raise ValueError(f'{task}: execution claims closure without complete proof')
    plan = read(task/'plan.json')
    slot, = plan['slots']
    name,session,period = slot['identity'],slot['session'],plan['tb_rate']['period_ns']
    case = task/name
    wifi = plan['tb_wifi']
    if (task.name!=plan['task'] or last['slot']!=name or wifi['session']!=session or wifi['seed']!=slot['physics_seed']
            or wifi['mode']!='good' or wifi['manual_loss'] or wifi['manual_delay_s']
            or plan['tb_light']['profile']!='light' or plan['tb_rate']['goal_ttl_ns']!=period
            or not period/NS==plan['decision_period_s']==slot['decision_period_s']):
        raise ValueError(f'{task}: unexpected rate or Wi-Fi configuration')
    audit = read(task/'audit'/f'{name}.json')
    comm = read(task/'comm-audit'/f'{name}.json')
    run = read(case/'result.json')
    gate = read(case/'controller/startup_gate.json')
    ports = read(case/'robot-ports.json')
    coordinator = read(task/f'{name}.time-control/coordinator.json')
    final = coordinator.get('final',{})
    if (any(e and (e['session']!=session or e['case']!=name) for e in (audit,comm))
            or progress and (progress['session']!=session or progress['identity']!=name)
            or ports and ports['session_id']!=session or final and final['session_id']!=session
            or gate and gate['contract']['decision_period_ns']!=period):
        raise ValueError(f'{task}: different work order')
    observed = proof.get('actual_window') or {}
    end = round(observed['end']*NS) if observed else None
    pacing = proof.get('pacing') or {}
    barrier = proof.get('decision_boundary_barrier',{})
    contact = audit.get('contact',{})
    faults = [f"{robot}:{p['motion']['fault']}" for robot,p in ports.get('robots',{}).items()
              if p['motion']['fault']]
    state = progress.get('state',last['state'])
    eligible = (state=='AUDITED' and comm.get('state')=='VERIFIED' and audit['observed_window_qualified']
                and not audit['positive_contact'] and contact['ros_qualified'] and contact['native_qualified'])
    if eligible and (comm['tb_wifi']!=wifi or comm['evidence']['light']['profile']!='light'
                     or not (pacing['pass_'] and barrier['pass_']) or exit_row['returncode']!=0):
        raise ValueError(f'{task}: conflicting original audit evidence')
    outcome = classify(audit,dict(metrics_qualified=eligible,run_error=run.get('error'),
                                  hazard=run.get('hazard'),protection_halts=faults))
    qualified = outcome in VALID
    errors = [last.get('error'),run.get('error'),run.get('hazard'),comm.get('error'),proof.get('original_gateway_failure')]
    errors += audit.get('gateway',{}).get('continuity',{}).get('errors',[])
    exits = [f"{f['executable']} exit {f['exit_code']}" for f in audit.get('launch_child_failures',[])]
    if exit_row['observer_returncode']:
        exits.append(f"observer exit {exit_row['observer_returncode']}")
    exits += [f'{key} exit {value}' for key,value in
              read(task/f'{name}.host-exit.json').get('controlled_time',{}).get('exits',{}).items() if value]
    errors += exits
    if not qualified and (task/f'{name}.audit.log').is_file() and not audit:
        errors.append((task/f'{name}.audit.log').read_text().strip().splitlines()[-1])
    row = dict(task=task.name,case=name,physics_seed=slot['physics_seed'],session=session,period_s=period/NS,
               arm=wifi['mode'],profile=plan['tb_light']['profile'],wifi_seed=wifi['seed'],
               nominal_hz=NS/period,state=state,communication=comm.get('state'),qualified=qualified,
               execution_state=last['state'],evidence='audited' if qualified else 'closed_diagnostic',
               outcome=outcome,host_exit=exit_row['returncode'],observer_exit=exit_row['observer_returncode'],
               started=run.get('smoke_started'),
               end_g=end/NS if end else None,end_reason=run.get('end_reason'),ros_qualified=contact.get('ros_qualified'),
               native_qualified=contact.get('native_qualified'),positive_contact=audit.get('positive_contact'),
               pacing_pass=pacing.get('pass_'),rtf=pacing.get('rtf'),barrier_pass=barrier.get('pass_'),
               clock_fault=final.get('failure'),gate_fault=gate.get('failure'),motion_faults=' | '.join(faults),
               exit_error=' | '.join(exits),error=' | '.join(str(e) for e in errors if e),
               review_reason=progress.get('reason'))
    if pacing:
        row.update(token_late_p95_ms=pacing['lateness_wall_ms']['p95'],
                   token_late_max_ms=pacing['lateness_wall_ms']['max'],
                   above_40ms_fraction=pacing['above_40wall_ms_fraction'])
    attempts = [e for e in gate.get('events',[]) if e['kind']=='decision_attempt']
    allocations,goals = dispatch(case,ports)
    slots = timing(attempts,allocations,coordinator,period,end)
    if row['clock_fault']:
        clock_fault(row,slots,coordinator)
    if gate or allocations or goals:
        row.update(summarize(slots,goals,allocations,end,period,ports))
    if qualified:
        if (row['applied']!=audit['totals']['decisions'] or row['applied']!=len(slots)
                or {g['uuid'] for g in goals}!=set(audit['actions'])
                or any(s['slot_g']!=s['entry_g'] or round(d['g']*NS)!=round(s['slot_g']*NS)
                       for s,d in zip(slots,audit['decisions'],strict=True))):
            raise ValueError(f'{task}: inconsistent decision or UUID counts')
        row.update(T95_s=audit['coverage']['T95_s'],T98_s=audit['coverage']['T98_s'],
                   tcp_p95_ms=comm['evidence']['admit_to_tcp_s']['p95']*1000,
                   expected_next=sum(a['planned_sim_ns']+period<=end and a['planned_sim_ns']+period<140*NS
                                     for a in attempts))
    row['rate_status'] = rate_status(row)
    return row,slots,goals


def main(tasks):
    runs,slots,goals = [],[],[]
    with (OUT/'schedule.csv').open() as stream:
        schedule = {e['task']:e for e in csv.DictReader(stream)}
    for name in tasks:
        task = ROOT/'local-runs'/name
        plan = schedule.get(name)
        with (task/'batch.lock').open() as lock:
            fcntl.flock(lock,fcntl.LOCK_SH|fcntl.LOCK_NB)
            run,ticks,commands = inspect(task,plan)
        if plan:
            if (any(str(run[k])!=plan[k] for k in ('session','case','physics_seed','wifi_seed','arm','profile'))
                    or run['period_s']!=int(plan['period_ms'])/1000):
                raise ValueError(f'{name}: schedule and actual work order differ')
            run = dict(plan,**run)
        runs.append(run)
        for collection,items in ((slots,ticks),(goals,commands)):
            collection.extend(dict(task=name,qualified=run['qualified'],**item) for item in items)
        print(name,run['rate_status'],run['outcome'],run.get('applied'),run.get('accepted'))
    OUT.mkdir(exist_ok=True)
    for name,rows in [('summary',runs),('slots',slots),('goals',goals)]:
        write(name+'.csv',rows)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tasks',nargs='+',required=True)
    main(parser.parse_args().tasks)
