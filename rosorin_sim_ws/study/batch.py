"""Serialize the matched ROSOrin trials. Each row owns a single-use work order."""
import argparse
import fcntl
import json
import os
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys
import time

from study.plan import HERE, ROOT, RUNS, read

sys.path.insert(0,str(ROOT))
from tools.tb_demo.runner import lab, occupied, outcome

PYTHON = '/usr/bin/python3'
WS = HERE.parent
ENV = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
           PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1')


def record(r, state, **fields):
    row = dict(task=r['task'], stage=r['stage'], case=r['case'], session=int(r['session']),
               utc=datetime.now(timezone.utc).isoformat(), state=state, **fields)
    with (HERE/'events.jsonl').open('a') as stream:
        print(json.dumps(row, ensure_ascii=False), file=stream)
    print(row, flush=True)


def commands(r):
    cmd = [PYTHON, '-B', '-m']
    opts = []
    if r['entry']=='tb_light':
        cmd += ['study.light', '--profile', r['profile']]
        opts = ['--period-s', r['period_s']]
    else:
        cmd += ['study.transports', r['entry']]
    cmd += ['--task', r['task'], '--arm', r['arm']]
    if r['stage']=='map-delay':
        cmd += ['--map-delay-s', r['condition'].split('+')[1]]
    return (cmd + opts + ['plan','--case',r['case'],r['seed'],r['session'],'--reuse-build','tbd2001'],
            cmd + ['run','--keep-raw'])


def check_plan(r):
    def load(task, file):
        return json.loads((RUNS/task/file).read_text())
    plan, ref = (load(r[k], 'plan.json') for k in ('task','reference'))
    slot, = plan['slots']
    assert slot['session']==int(r['session']) and plan['rosorin']['robot']=='ROSOrin_Mecanum'
    assert plan['decision_period_s']==int(r['period_s'])
    for key in ('identity','physics_seed','network_seed','frontier_variant','assignment_variant','coordination_variant'):
        if slot[key]!=ref['slots'][0][key]:
            raise ValueError(f"Mismatch in {key}: {r['task']}")
    ref['tb_wifi']['session'] = int(r['session'])  # Each attempt uses a new session.
    for key in ('decision_period_s','tb_light','tb_rate','tb_hold','map_delay_ns','tb_compact','tb_wifi'):
        if plan.get(key)!=ref.get(key):
            raise ValueError(f"Mismatch in {key}: {r['task']}")
    scene, original = (load(r[k], 'scenes/'+r['case']+'.json') for k in ('task','reference'))
    if any(scene[k]!=original[k] for k in ('robots','world_sha256')):
        raise ValueError('World or initial poses differ from reference')


def finish(r, rc):
    case=RUNS/r['task']/r['case']
    journal=case.parent/'execution.jsonl'
    if not journal.exists():
        raise RuntimeError(f'{r["task"]}: no admission, inspect logs')
    state=json.loads(journal.read_text().splitlines()[-1])['state']
    if state in ('ADMITTED','HOST_STARTED'):
        raise RuntimeError(f'{r["task"]}: unresolved owner, inspect before continuing')
    result=outcome(case)
    record(r,'AUDITED' if result['qualified'] else 'REVIEW', exit_state=state,rc=rc, **result)


def execute(r):
    if (RUNS/r['task']).exists():
        raise FileExistsError(r['task'])
    plan, run = commands(r)
    with (HERE/'logs'/(r['task']+'.log')).open('x') as log:
        record(r,'PLAN',command=plan)
        subprocess.run(plan,cwd=WS,env=ENV,check=True,stdout=log,stderr=subprocess.STDOUT)
        check_plan(r)
        while occupied():
            time.sleep(10)
        status=lab('status')
        protect=status['automatic'] and not status['protected']
        if protect:
            lab('protect')
        try:
            record(r,'RUN',command=run,automatic=status['automatic'],available_gb=status['avail'],free_gb=status['free'])
            rc=subprocess.run(run,cwd=WS,env=ENV,stdout=log,stderr=subprocess.STDOUT).returncode
        finally:
            if protect:
                lab('balance')
        finish(r,rc)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('start', type=int)
    parser.add_argument('end', type=int)
    args=parser.parse_args()
    rows=read(HERE/'schedule.csv')
    if not 1<=args.start<=args.end<=len(rows):
        parser.error('Select an inclusive range in schedule.csv')
    with (HERE/'batch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for row in rows[args.start-1:args.end]:
            if (HERE/'pause').exists():
                break
            if row['task']=='tboz01':
                # First trial was dispatched separately before this list was assembled.
                check_plan(row)
                while subprocess.run(['systemctl','--user','is-active','--quiet','rosorin-z1']).returncode==0:
                    time.sleep(10)
                finish(row,None)
            else:
                execute(row)


if __name__=='__main__':
    main()
