"""Seal and run task-owned Waffle exploration with a central T98 exit."""
import argparse
import fcntl
from pathlib import Path
import re
import signal
import subprocess
import sys
from unittest.mock import patch

from tools.tb_compare import batch as base, prepare as orders
from tools.tb_compare.batch import REPO, read, run
from tools.tb_final import batch as layouts


CODE = Path(__file__).resolve().parent
REVISION = 'central-quality-t98-v1'
RUNNER = REPO/'workspace/gz01/run_case.py'
RUNNER_KEY = 'gz01/run_case.py'


def condition(identity):
    if not re.fullmatch(f'[{layouts.MAPS}][1-9][0-9]?f[01]a[0-3]',identity):
        raise ValueError(f'Expected a Waffle map, number 1–99, F0/F1 and A0–A3: {identity}')
    return dict(reference=identity[0], frontier_variant=identity[-4:-2].upper(),
                assignment_variant=identity[-2:].upper(), coordination_variant='C0')


def sources(config):
    return layouts.sources(config) + [
        CODE/name for name in ('batch.py','audit.py','gateway.py','runtime.py','thresholds.py','run_case.patch')
    ] + [REPO/name for name in (
        'tools/exp02/runtime_shim.py','tools/exp02/analyze.py','tools/exp04/gains.py',
        'tools/analyze_t95_views.py','workspace/gz01/metrics.py',
        'workspace/src/multi_robot_exploration/multi_robot_exploration/rl_world.py',
        'local-runs/q418/post_case.py','local-runs/q418/run_batch.py')]


def schedule(name, cases):
    slots = []
    names, sessions = set(), set()
    for identity, physical, session in cases:
        config = condition(identity)
        seed, session = int(physical), int(session)
        # action_wire uses the high 32 bits of a uint64 RPC ID for this session.
        if identity in names or session in sessions or not 0 < seed < 2**32 or not 0 < session < 2**32:
            raise ValueError(f'Duplicate ID/session or invalid seed/session for {identity}')
        names.add(identity)
        sessions.add(session)
        slots.append(dict(index=len(slots)+1, identity=identity, session=session,
                          physics_seed=seed, network_seed=layouts.NATIVE[identity[0]], **config))
    return dict(task=name, protocol=REVISION, window_g=[20,140], slots=slots)


def runner_overlay(task):
    """Change only the new task's runner and bwrap copy. Keep original source checks."""
    derived = task/'t98-runner.py'
    with (CODE/'run_case.patch').open('rb') as changes:
        subprocess.run(['patch','--batch','--fuzz=0','-o',derived,RUNNER],
                       stdin=changes, cwd=REPO, check=True)
    shims = run.make_shims(task)
    bwrap = task/'shim/bwrap'
    text = bwrap.read_text()
    marker = "            shim = '/mnt/'"
    if text.count(marker) != 1:
        raise ValueError('Original EXP-02 boot mount site changed')
    mount = """            pos = argv.index('--chdir')
            argv[pos:pos] = ['--ro-bind', str(repo / ready['tb_t98']['runner']),
                             '/mnt/workspace/gz01/run_case.py']
"""
    bwrap.write_text(text.replace(marker,mount+marker))
    return derived, shims


def plan(task, manifest):
    base_hash = read(run.TEMPLATE)['source_sha256_relative_worktree'][RUNNER_KEY]
    if run.digest(RUNNER) != base_hash:
        raise ValueError('The original GZ01 runner differs from its source binding')
    keys = tuple(dict.fromkeys(slot['reference'] for slot in manifest['slots']))
    with patch.object(layouts,'MAPS',keys):
        layouts.plan(task, manifest)
    derived, shims = runner_overlay(task)
    runner, digest = run.relative(derived), run.digest(derived)
    save = run.save

    def seal(path, value):
        if path.parent == task/'prepared':
            ready = value['ready']
            bindings = ready['source_sha256_relative_worktree']
            if bindings[RUNNER_KEY] != base_hash:
                raise ValueError('Unexpected runner template')
            bindings[RUNNER_KEY] = digest
            ready['tb_t98'] = dict(id=REVISION, runner=runner, base_runner_sha256=base_hash)
            ready['exp02']['source_bindings'][runner] = digest
            ready['coordination_variant']['source_sha256'][runner] = digest
            ready['evaluation'] = dict(entry='tools/tb_t98/audit.py', primary='T98',
                                       milestone='T95', task_window_g=[20,140],
                                       source='central-map-capture', truth_to_policy=False)
            ready['actual_parameters']['metric'] = (
                'First quality-valid central receipts: T95 milestone, T98 orderly stop, 120 s maximum')
            ready['monitoring_contract']['post_exit_analysis'] = (
                'Only after all owners and writers exit and copying is complete: verify post_case, '
                'pacing and the actual observed window, then compare central T95/T98 with the '
                'retained gateway samples. No active bag or native ledger reads. '
                'Do not repeat successful analysis.')
            ready['purpose'] = ready['formal_checkpoint']['scope'] = (
                'Waffle ROS-direct exploration with independent central T98 stop')
        save(path,value)

    # make_shims() checks pristine copies, so construct them once before applying
    # the one task-specific mount, then bind the same three files in every case.
    with patch.multiple(orders,condition=condition,sources=sources), \
            patch.object(run,'make_shims',return_value=shims), patch.object(run,'save',seal):
        for slot in manifest['slots']:
            orders.prepare(task,slot)


def execute(task, slot):
    name = slot['identity']
    prepared = read(task/'prepared'/f'{name}.json')
    if (prepared['slot']['id'] != name or prepared['slot']['session_id'] != slot['session']
            or prepared['ready']['tb_t98']['id'] != REVISION):
        raise ValueError(f'{name}: mismatched T98 work order')
    events = base.states(task,name)
    if not events:
        try:
            base.invoke([sys.executable,'-B','tools/exp02/run.py','--task',task.name,'run',name],
                        task/f'{name}.run.log')
        except subprocess.CalledProcessError as error:
            # EXP-02 returns 2 for a closed run shorter than its original budget.
            if error.returncode != 2:
                raise
            events = base.states(task,name)
            if not (events and events[-1]['state']=='STOPPED_WITH_CLOSURE'
                    and events[-1]['host_returncode']==0):
                raise
        else:
            events = base.states(task,name)
    last = events[-1]
    if last['state'] not in ('QUALIFIED_WINDOW','STOPPED_WITH_CLOSURE') or last['host_returncode'] != 0:
        raise RuntimeError(f"{name}: preserved {last['state']}, cannot audit or repeat")
    audit = task/'audit'/f'{name}.json'
    if not audit.exists():
        base.invoke([sys.executable,'-B','-m','tools.tb_t98.audit',run.relative(task/name)],
                    task/f'{name}.audit.log')
    row = read(audit)
    if (row['case'] != name or row['session'] != slot['session'] or
            row['variant'] != slot['assignment_variant'] or row['frontier_variant'] != slot['frontier_variant']):
        raise ValueError(f'{name}: audit identity mismatch')
    qualified = row['observed_window_qualified'] and not row['positive_contact']
    exit_record, = (e for e in events if e['state']=='HOST_EXITED')
    contact, coverage = row['contact'], row['coverage']
    base.record(task,slot,'AUDITED' if qualified else 'UNQUALIFIED_PRESERVED',
                audit=run.relative(audit), end_reason=row['end_reason'], actual_window=row['actual_window'],
                T95_s=coverage['T95_s'], T98_s=coverage['T98_s'], status=coverage['status'],
                observed_window_qualified=qualified, decisions=row['totals']['decisions'],
                ros_qualified=contact['ros_qualified'], native_qualified=contact['native_qualified'],
                positive_contact=row['positive_contact'], observer_returncode=exit_record['observer_returncode'],
                native_observer_returncode=exit_record['native_observer_returncode'])
    if not qualified:
        raise RuntimeError(f'{name}: unqualified observed window, retained for review')


def main(*, safe=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',required=True)
    commands = parser.add_subparsers(dest='action', required=True)
    planning = commands.add_parser('plan')
    if safe:
        planning.add_argument('--period-s', type=int, choices=(5,2), default=5,
                              help='Allocation period in simulation seconds, fixed for this task')
    planning.add_argument('--case',action='append',nargs=3, required=True,
                                             metavar=('ID','PHYSICS_SEED','SESSION'))
    commands.add_parser('run').add_argument('--limit',type=int,default=1)
    args = parser.parse_args()
    if not re.fullmatch('tb[a-z0-9-]{1,10}',args.task):
        parser.error('Expected a short task name beginning with tb')
    task = REPO/'local-runs'/args.task
    if args.action=='plan':
        return plan(task,schedule(task.name,args.case, **({'period_s':args.period_s} if safe else {})))
    if args.limit < 1:
        parser.error('--limit must be positive')
    with (task/'batch.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest = read(task/'plan.json')
        slots = manifest['slots']
        options = dict(period_s=manifest['decision_period_s']) if safe else {}
        if manifest != schedule(task.name,[(s['identity'],s['physics_seed'],s['session']) for s in slots], **options):
            raise ValueError('Work order does not belong to this T98 task')
        progress = task/'progress.jsonl'
        done = base.lines(progress) if progress.exists() else []
        for i,entry in enumerate(done):
            if (entry['state'] != 'AUDITED' or entry['identity'] != slots[i]['identity']
                    or entry['session'] != slots[i]['session']):
                raise ValueError('Prior T98 attempts require review')
        stopping = False

        def stop(signum, frame):
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        for slot in slots[len(done):len(done)+args.limit]:
            if stopping:
                break
            execute(task,slot)


if __name__ == '__main__':
    main()
