"""Matched single-AP Light trials. Run from rosorin_sim_ws with -m study.paired.

plan [FIRST [LAST]] prepares orders only. run with the same arguments prepares
missing orders, then runs each once. With no indices, process positions 1–18.
Use run POSITION --retry NEW_TASK NEW_SESSION for a separate replacement.
"""
import argparse
import csv
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

WS = Path(__file__).resolve().parents[1]
OUT = WS/'study/paired30'
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
sys.path.insert(0, str(REPO))
from tools.tb_demo.runner import PYTHON, RUNS, lab, occupied, outcome, read

ENV = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
           PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1')
CLOSED = {'STOPPED_WITH_CLOSURE', 'UNQUALIFIED_PRESERVED', 'QUALIFIED_WINDOW'}
# x and z follow results/tb-rate/summary.csv (1000 ms), w follows tb-final/pairs.csv.
SEEDS = {'x': (1391281982, 71534318, 1046384817),
         'z': (431249825, 1581863317, 1924404388),
         'w': (620293406, 532638113, 434091983)}


def schedule():
    rows = []
    sides = ('ROSOrin', 'Waffle')
    for i in range(3):
        for key, seeds in SEEDS.items():
            for platform in sides:
                n = len(rows)+1
                rows.append(dict(task=f'tbpc30{n:02}', case=f'{key}{i+1}f1a2',
                                 seed=seeds[i], session=2026393000+n, platform=platform))
            sides = sides[::-1]
    return rows


def record(row, state, **fields):
    event = dict(row, utc=datetime.now(timezone.utc).isoformat(), state=state, **fields)
    with (OUT/'events.jsonl').open('a') as stream:
        print(json.dumps(event, ensure_ascii=False), file=stream)
    print(row['task'], row['case'], row['platform'], state, fields, flush=True)


def verify(row, task):
    plan = read(task/'plan.json')
    slot, = plan['slots']
    wifi = plan['tb_wifi']
    if (plan['task'] != row['task'] or slot['identity'] != row['case']
            or not slot['session'] == row['session'] == wifi['session']
            or not slot['physics_seed'] == row['seed'] == wifi['seed']
            or ('rosorin' in plan) != (row['platform']=='ROSOrin')
            or plan['decision_period_s'] != 1 or plan['tb_rate']['goal_ttl_ns'] != 10**9
            or wifi['mode'] != row.get('arm','good') or plan['tb_light']['profile'] != 'light'):
        raise ValueError(f'{task.name}: plan differs from schedule')
    ready = read(task/'prepared'/(row['case']+'.json'))['ready']
    return ready['ram_storage_contract']


def invoke(row, action, args):
    entry = 'team.py' if row['platform']=='ROSOrin' else 'waffle.py'
    if 'arm' in row:
        entry = 'radio_order.py'
    cmd = [PYTHON, '-B', entry, '--task', row['task'], '--arm', row.get('arm','good'), action, *args]
    with (OUT/f"{row['task']}.{action}.log").open('x') as log:
        record(row, action.upper(), command=cmd)
        return subprocess.run(cmd, cwd=WS, env=ENV, stdout=log, stderr=subprocess.STDOUT).returncode


def execute(row, mode):
    task = RUNS/row['task']
    journal = task/'execution.jsonl'
    if journal.exists():
        state = json.loads(journal.read_text().splitlines()[-1])['state']
        if state not in CLOSED:
            raise RuntimeError(f'{task.name}: unresolved execution {state}')
        print(task.name, 'already attempted', state, flush=True)
        return
    if (OUT/f'{task.name}.run.log').exists():
        raise RuntimeError(f'{task.name}: previous attempt lacks an execution record')
    if not task.exists():
        rc = invoke(row, 'plan', ['--case',row['case'],str(row['seed']),str(row['session']),
                                  '--reuse-build','tbd2001'])
        if rc:
            record(row, 'PLAN_FAILED', rc=rc)
            raise RuntimeError(f'{task.name}: plan failed')
    ram = verify(row, task)
    if mode == 'plan':
        return
    while occupied():
        time.sleep(5)
    status = lab('status')
    # The production preflight enforces the exact MemAvailable and tmpfs limits.
    if status['free']*2**30 < ram['evidence_budget_bytes'] + ram['reserved_free_bytes']:
        raise RuntimeError(f'{task.name}: insufficient disk for raw evidence')
    protect = status['automatic'] and not status['protected']
    if protect:
        lab('protect')
    try:
        record(row, 'RESOURCES', automatic=status['automatic'], protected=protect or status['protected'],
               available_gb=status['avail'], free_gb=status['free'], threads=status['threads'])
        rc = invoke(row, 'run', ['--keep-raw'])
    finally:
        if protect:
            lab('balance')
    state = json.loads(journal.read_text().splitlines()[-1])['state'] if journal.exists() else None
    if state not in CLOSED:
        record(row, 'UNRESOLVED', execution=state, rc=rc)
        raise RuntimeError(f'{task.name}: inspect logs before resuming')
    result = outcome(task/row['case']) if state!='UNQUALIFIED_PRESERVED' else dict(qualified=False)
    record(row, 'AUDITED' if not rc and result['qualified'] else 'REVIEW',
           execution=state, rc=rc, **result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('plan','run'))
    parser.add_argument('first', nargs='?', type=int)
    parser.add_argument('last', nargs='?', type=int)
    parser.add_argument('--retry', nargs=2, metavar=('NEW_TASK','NEW_SESSION'))
    args = parser.parse_args()
    rows = schedule()
    start = args.first if args.first is not None else 1
    end = args.last if args.last is not None else (start if args.first else len(rows))
    if not 1 <= start <= end <= len(rows):
        parser.error(f'Select an inclusive range within 1–{len(rows)}')
    selected = rows[start-1:end]
    if args.retry:
        name, session = args.retry
        if (len(selected)!=1 or not re.fullmatch('tb[a-z0-9-]{1,10}',name)
                or not session.isdecimal() or not 0 < int(session) < 2**32
                or any(name==r['task'] or int(session)==r['session'] for r in rows)):
            parser.error('Use a single position and distinct task name and session for a retry')
        selected = [dict(selected[0], task=name, session=int(session), retry_of=selected[0]['task'])]
    OUT.mkdir(exist_ok=True)
    with (OUT/'batch.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path = OUT/'schedule.csv'
        if not path.exists():
            with path.open('x',newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        else:
            with path.open() as stream:
                if list(csv.DictReader(stream)) != [{k:str(v) for k,v in r.items()} for r in rows]:
                    raise ValueError('Existing schedule differs from the fixed matched blocks')
        for row in selected:
            if (OUT/'pause').exists():
                break
            execute(row, args.mode)


if __name__ == '__main__':
    main()
