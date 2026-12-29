"""Run an explicitly selected slice of the registered Light/good schedule once.

Position 1 is a separate pilot. The outer driver never retries or changes the
original qualification. An approved clock timeout with an unsuccessful time seal
can only be skipped after administrative review. No evidence or RAM is removed.
"""
import argparse
import csv
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import subprocess

from tools.exp02.run import run_batch
from tools.tb_compare.batch import raw_ros_contacts, review, states
from .budget import OUT, ROOT, historical
from .grid import settings


STUDY = ROOT/'local-runs/tbrate28'
PYTHON = '/usr/bin/python3'
ENV = dict(os.environ,PWD=str(ROOT),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',
           PYTHONDONTWRITEBYTECODE='1')


def read(path):
    return json.loads(path.read_bytes())


def schedule():
    reference = {r['block']:r for r in historical()}
    with (OUT/'schedule.csv').open() as f:
        rows = list(csv.DictReader(f))
    for i,row in enumerate(rows,1):
        prior = reference[row['block']]
        settings(int(row['period_ms']))
        if (row['position']!=str(i) or row['task']!=f'tbrate28{i:02d}'
                or int(row['session'])!=2026380000+i or row['reference_task']!=prior['task']
                or any(row[k]!=prior[k] for k in ('arm','profile','case','physics_seed','wifi_seed'))):
            raise ValueError(f'Unexpected schedule entry {i}')
    return rows


def record(row,state,**fields):
    item = dict(utc=datetime.now(timezone.utc).isoformat(),task=row['task'],case=row['case'],
                period_ms=int(row['period_ms']),session=int(row['session']),state=state,**fields)
    line = json.dumps(item,ensure_ascii=False,allow_nan=False)
    with (STUDY/'execution.jsonl').open('a') as stream:
        print(line,file=stream)
    print(line,flush=True)


def resources():
    ws = ROOT.parents[1]
    panel = json.loads(subprocess.check_output([PYTHON,'lab-share/lab.py','status'],cwd=ws))
    if panel['error'] or (panel['automatic'] and not panel['protected']):
        raise RuntimeError('Review host status before running')
    group = Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[1].lstrip('/')
    return dict(automatic=panel['automatic'],protected=panel['protected'],avail=panel['avail'],
                free=panel['free'],cpu=panel['cpu'],cpu_max=(group/'cpu.max').read_text().strip(),
                memory_max=(group/'memory.max').read_text().strip())


def sealed(row,task):
    plan = read(task/'plan.json')
    slot, = plan['slots']
    order = read(task/'prepared'/f"{row['case']}.json")
    ready = order['ready']
    config = settings(int(row['period_ms']))
    if (plan['task']!=task.name or slot['identity']!=row['case'] or slot['session']!=int(row['session'])
            or slot['physics_seed']!=int(row['physics_seed']) or plan['tb_wifi']['mode']!='good'
            or plan['tb_wifi']['seed']!=int(row['wifi_seed']) or plan['tb_wifi']['session']!=slot['session']
            or plan['tb_light']['profile']!='light' or ready['tb_light']!=plan['tb_light']
            or ready['tb_wifi']!=plan['tb_wifi'] or ready['tb_rate']!=config or plan['tb_rate']!=config
            or not plan['decision_period_s']==slot['decision_period_s']==config['period_ms']/1000
            or ready['tb_t98']['startup_contract']['decision_period_ns']!=config['period_ns']):
        raise ValueError(f'{task}: order does not match schedule')
    return order['slot']


def observations(task,name):
    with (task/'observe'/f'{name}.native.jsonl').open() as stream:
        final = json.loads(list(stream)[-1])
    if final['kind']!='native_end' or not final['stamp_trace_complete'] or final['serialization_errors']:
        raise RuntimeError(f'{task}: incomplete native observer')
    return final,final['retained_pairs'] or raw_ros_contacts(task/'observe'/f'{name}.jsonl')


def review_timeout(row,task,slot,*,recorded=None):
    """Only approved clock timeouts. Keep the original stop/closure verdict."""
    name = slot['id']
    history = states(task,name)
    if not history or history[-1]['state'] not in ('UNQUALIFIED_PRESERVED','STOPPED_WITH_CLOSURE'):
        return False
    closed = history[-1]['state']=='STOPPED_WITH_CLOSURE'
    seal = "Controlled-time seal failed: RuntimeError('Expected seal lacks final physical stop/authority/RPC closure')"
    if closed and released(task,slot,history)['original_hazard']!=seal:
        return False
    exited, = (e for e in history if e['state']=='HOST_EXITED')
    host = read(task/f'{name}.host-exit.json')
    control = host['controlled_time']
    final = control['coordinator_final']
    cleanup = host['cli_daemon_cleanup']
    result = read(task/name/'result.json')
    timeout = final['failure']
    prefix = 'Network guardian INVALID: '
    session = int(row['session'])
    ready = read(task/'ready'/f'{name}.json')
    planned = read(task/'prepared'/f'{name}.json')['ready']
    if (int(row['position'])<3 or (task/'progress.jsonl').exists()!=(recorded is not None)
            or (task/'driver-logs/pilot.exit').read_text().strip()!='1'
            or not exited['returncode']==host['runner_exit']==1 or exited['observer_returncode']!=0
            or host['hub_exit']!=0 or host['controller_exit']['returncode']!=0
            or not cleanup['target_process_exited'] or not cleanup['no_TERM_or_KILL']
            or control['forced_owned_groups'] or not final['authority_exited']
            or final['physics_failed'] or final['physical_RPC_inflight']
            or timeout not in ('fixed_attempt_entry_ACK_wall_timeout','actual_clock_progress_wall_timeout')
            or not final['session_id']==cleanup['session_id']==host['controller_exit']['session_id']==session
            or any(ready[k]!=planned[k] for k in ('tb_rate','tb_wifi','tb_light','exp02'))
            or result['hazard']!=seal or result['observed_stop']!=closed
            or result.get('stop_error')!=(None if closed else 'Observed motion stop not confirmed')):
        raise RuntimeError(f'{task}: outside approved clock timeout review')
    cause = result['error']
    if cause.startswith(prefix):
        error = json.loads(cause[len(prefix):])
        cause = error['reason']
        if error['session_id']!=session or cause not in (
                'time_control_failure:'+timeout,'R_sim_clock_progress_wall_timeout'):
            raise RuntimeError(f'{task}: mismatched guardian failure')
    elif not closed or cause not in [f'tb{i} motion stopped: late_goal_acceptance' for i in (1,2,3)]:
        raise RuntimeError(f'{task}: unexpected stop reason: {cause}')
    native,contact = observations(task,name)
    if (contact or native['last_sim_ns']!=final['physical_ns']
            or native['max_sim_gap_ns']>1_000_000 or native['nonincreasing_sim_packets']):
        raise RuntimeError(f'{task}: mismatched failure or safety evidence')
    disposition = ('Stop and RPC closure confirmed, failed time seal.' if closed
                   else 'Physical stop/RPC closure unconfirmed; retain RAM.')
    reason = (f'{timeout} ({cause}); {name}.host-exit.json and observe/{name}.* show '
              f'process exit and no observed contact. {disposition} Missing outcome, no retry.')
    if recorded is not None:
        if recorded['reason']!=reason:
            raise RuntimeError(f'{task}: prior clock review reason mismatch')
        return True
    planned_slot, = read(task/'plan.json')['slots']
    review(task,planned_slot,argparse.Namespace(action='review-skip',identity=name,reason=reason))
    record(row,'REVIEWED_SKIP',original_state=history[-1]['state'],reason=reason)
    return True


def released(task,slot,history):
    name = slot['id']
    if not history or history[-1]['state'] not in ('QUALIFIED_WINDOW','STOPPED_WITH_CLOSURE'):
        raise RuntimeError(f'{task}: no complete closure record')
    exited, = (e for e in history if e['state']=='HOST_EXITED')
    if exited['observer_returncode'] is None or exited['returncode']!=history[-1]['host_returncode']:
        raise RuntimeError(f'{task}: incomplete process exits')
    folder = task/'post-exit'/name
    proof = read(folder/'proof.json')
    run_batch.verify_post_exit(proof,slot)
    ram = read(folder/'RAM-release.json')
    if (not ram['disk_raw_retained'] or ram['source']!=slot['native_evidence_ram']
            or Path(ram['source']).exists() or not proof['engineering_checks']['identity_config_source']):
        raise RuntimeError(f'{task}: unresolved memory or configuration')
    return proof


def closure(task,slot):
    name = slot['id']
    proof = released(task,slot,states(task,name))
    audit = task/'audit'/f'{name}.json'
    if audit.is_file():
        contact = read(audit)['positive_contact']
    else:
        # A stopped clock or rejected goal may prevent the full audit. Inspect
        # only closed observation files, never a live bag or a radio ledger.
        _,contact = observations(task,name)
    if contact or proof['original_hazard']:
        raise RuntimeError(f"{task}: contact or hazard, pause for review: {proof['original_hazard']}")
    return proof


def previous_finished(row,task):
    slot = sealed(row,task)
    progress = task/'progress.jsonl'
    status = read(progress) if progress.is_file() else {}
    if status.get('state')=='REVIEWED_SKIP':
        # Recheck the recorded disposition without appending a second review.
        name = slot['id']
        history = states(task,name)
        host = read(task/f'{name}.host-exit.json')
        cleanup = host['cli_daemon_cleanup']
        started, = (e for e in history if e['state']=='HOST_STARTED')
        pids = set(cleanup['original_recorded_pids'])
        pids.update(started[k] for k in ('pid','observer_pid','native_observer_pid'))
        if (status['identity']!=name or status['session']!=slot['session_id']
                or status['original_state']!=history[-1]['state'] or not host['end_utc']
                or host['controlled_time']['remaining_owned_groups'] or not cleanup['cleanup_pass']
                or not cleanup['all_recorded_pids_gone'] or any(Path(f'/proc/{pid}').exists() for pid in pids)):
            raise RuntimeError(f'{task}: prior review not confirmed')
        if status['original_state']=='STOPPED_WITH_CLOSURE':
            released(task,slot,history)
            if observations(task,name)[1]:
                raise RuntimeError(f'{task}: contact during previously reviewed trial')
        elif not review_timeout(row,task,slot,recorded=status):
            raise RuntimeError(f'{task}: unsupported prior review')
    elif not review_timeout(row,task,slot):
        closure(task,slot)


def execute(row):
    task = STUDY.parent/row['task']
    cmd = [PYTHON,'-B','-m','tools.tb_rate','--task',task.name,'--arm','good']
    plan = [*cmd,'plan','--period-ms',row['period_ms'],'--case',row['case'],
            row['physics_seed'],row['session'],'--reuse-build','tbd2001']
    with (STUDY/f'{task.name}.plan.log').open('x') as log:
        record(row,'PLANNING',resources=resources(),command=plan)
        subprocess.run(plan,cwd=ROOT,env=ENV,stdout=log,stderr=subprocess.STDOUT,
                       start_new_session=True,check=True)
    slot = sealed(row,task)
    logs = task/'driver-logs'
    with (logs/'pilot.log').open('x') as log:
        with subprocess.Popen([*cmd,'run'],cwd=ROOT,env=ENV,stdin=subprocess.DEVNULL,
                              start_new_session=True,stdout=log,stderr=subprocess.STDOUT) as child:
            (logs/'pilot.pid').write_text(f'{child.pid}\n')
            record(row,'RUNNING',pid=child.pid)
            code = child.wait()
    (logs/'pilot.exit').write_text(f'{code}\n')
    if code and review_timeout(row,task,slot):
        return
    proof = closure(task,slot)
    if code:
        record(row,'CLOSED_FAILED',returncode=code,error=proof['original_run_error'],
               gateway_error=proof['original_gateway_failure'],end_reason=proof['original_end_reason'])
        return
    status = read(task/'progress.jsonl')
    comm = read(task/'comm-audit'/f"{slot['id']}.json")
    if (status['state']!='AUDITED' or comm['state']!='VERIFIED' or status['identity']!=slot['id']
            or comm['case']!=slot['id'] or not status['session']==comm['session']==slot['session_id']
            or comm['tb_wifi']!=read(task/'plan.json')['tb_wifi']):
        raise ValueError(f'{task}: audit or communication identity mismatch')
    record(row,'AUDITED',returncode=code,**{k:status[k] for k in ('status','T95_s','T98_s','decisions')})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first',type=int,required=True)
    parser.add_argument('--last',type=int,required=True)
    args = parser.parse_args()
    rows = schedule()
    if not 2<=args.first<=args.last<=len(rows):
        parser.error('Select a nonempty inclusive range after pilot 01')
    STUDY.mkdir(exist_ok=True)
    with (STUDY/'serial.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        previous = rows[args.first-2]
        task = STUDY.parent/previous['task']
        if not (task/'driver-logs/pilot.exit').is_file():
            raise RuntimeError(f'{task}: previous run not confirmed finished')
        previous_finished(previous,task)
        for row in rows[args.first-1:args.last]:
            if (STUDY.parent/row['task']).exists():
                raise FileExistsError(row['task'])
            try:
                execute(row)
            except Exception as error:
                record(row,'PAUSED',reason=str(error))
                raise


if __name__=='__main__':
    main()
