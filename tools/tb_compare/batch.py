"""Serial Waffle comparison. Preview is read-only. Only "run" starts the simulation."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import random
import re
import signal
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from net01.cli_daemon_cleanup import recorded_pids
from tools.tb_compare.prepare import REPO, condition, prepare, read, run, slot_for

lines = run.post_case.lines
NETWORK_SEEDS = dict(z=479204223, w=431753813, p=62770511, r=2026124100)


def schedule(name):
    # Williams rows. The second replicate reverses each map's first ordering.
    # The last four rows form two additional reversed pairs.
    seeds = iter(random.Random(2026121504).sample(range(1, 2**31), 12))
    slots = []
    for repeat, maps in enumerate(('zwpr', 'wprz', 'przw'), 1):
        for key in maps:
            m = 'zwpr'.index(key)
            offset = (m, m+4, (1, 0, 5, 4)[m])[repeat-1] + 6
            seed = next(seeds)
            for v in (0, 1, 7, 2, 6, 3, 5, 4):
                f, a = divmod((v + offset) % 8, 4)
                identity = f'{key}{repeat}f{f}a{a}'
                index = len(slots) + 1
                slots.append(dict(index=index, round=repeat, block=identity[:2], identity=identity,
                                  session=2026128000+index, physics_seed=seed,
                                  network_seed=NETWORK_SEEDS[key], **condition(identity)))
    return dict(task=name, window_g=[20, 140], slots=slots)


def invoke(cmd, log):
    with log.open('x') as stream:
        subprocess.run(cmd, cwd=REPO, env=dict(os.environ, PWD=str(REPO)), stdout=stream,
                       stderr=subprocess.STDOUT, check=True, start_new_session=True)


def plan(task, manifest):
    from tools.exp06 import fixtures
    task.mkdir()
    run.save(task / 'plan.json', manifest)
    fixtures.FIXTURES = task / 'fixtures'
    for key in 'zwpr':
        fixtures.qualify(key)
    (task / 'observe').mkdir()
    invoke(['bash', 'net01/ros-python.sh', '/mnt/tools/exp02/native_contacts.py', '--output',
            '/mnt/' + run.relative(task / 'observe/build-placeholder.jsonl'), '--build-only'], task / 'build.log')


def states(task, name):
    journal = task / 'execution.jsonl'
    return [e for e in lines(journal) if e['slot'] == name] if journal.exists() else []


def record(task, slot, state, **fields):
    entry = run.run_batch.append(task / 'progress.jsonl', slot['identity'], state,
                                 index=slot['index'], identity=slot['identity'], session=slot['session'], **fields)
    print(json.dumps(entry, ensure_ascii=False), flush=True)


def active_slot(task, slot):
    if (task / (slot['identity'] + 'r.retry.json')).exists():
        return slot_for(task, slot['identity'] + 'r')
    return slot


def raw_ros_contacts(path):
    """A stale /clock can exclude received frames from the aligned ROS summary."""
    count = 0
    with path.open('rb') as stream:
        for line in stream:
            if not line.startswith(b'{"kind":"contacts",') or b'"states":[]' in line:
                continue
            row = json.loads(line)
            stamp = row['source_sim_ns'] or row['clock_sim_ns']
            if stamp is None or 20_000_000_000 <= stamp <= 140_000_000_000:
                for pair in row['states']:
                    if not any('ground_plane' in pair[k].split('::') for k in ('collision1_name','collision2_name')):
                        count += 1
    return count


def review(task, slot, args):
    """Preserve an unsuccessful attempt. Only pre-autonomy failures may receive a successor."""
    name = slot['identity']
    events = states(task, name)
    if (args.identity != name or not args.reason.strip() or not events
            or events[-1]['state'] not in ('UNQUALIFIED_PRESERVED', 'STOPPED_WITH_CLOSURE')):
        raise ValueError('Only the current unsuccessful attempt can be reviewed')
    host = read(task / f'{name}.host-exit.json')
    start, = (e for e in events if e['state'] == 'HOST_STARTED')
    pids = set(recorded_pids(task / name))
    pids.update(start[k] for k in ('pid', 'observer_pid', 'native_observer_pid'))
    cleanup = host['cli_daemon_cleanup']
    if (not host['end_utc'] or host['controlled_time']['remaining_owned_groups']
            or not cleanup['cleanup_pass'] or not cleanup['all_recorded_pids_gone']
            or not any(e['state'] == 'HOST_EXITED' for e in events)
            or any(Path(f'/proc/{pid}').exists() for pid in pids)):
        raise RuntimeError('Host, observers or owned processes not confirmed gone')
    if args.action == 'review-skip':
        return record(task, slot, 'REVIEWED_SKIP', reason=args.reason, original_state=events[-1]['state'])
    if name.endswith('r'):
        raise ValueError('Only one startup successor per scheduled arm is allowed')
    result = read(task / name / 'result.json')
    if result['smoke_started'] is not False or result.get('autonomy_start_sim') is not None:
        raise ValueError('Autonomy started. Do not replace this window.')
    successor = dict(slot, identity=name+'r', session=slot['session']+100)
    run.save(task / f'{name}r.retry.json', successor)
    run.run_batch.append(task / 'reviews.jsonl', name, 'STARTUP_FAILURE', reason=args.reason,
                         original_state=events[-1]['state'], successor=successor['identity'])
    prepare(task, successor)


def execute(task, slot):
    name = slot['identity']
    sealed = read(task / 'prepared' / f'{name}.json')
    if sealed['slot']['session_id'] != slot['session'] or sealed['slot']['id'] != name:
        raise ValueError(f'{name}: unexpected prepared identity')
    events = states(task, name)
    if not events:
        invoke([sys.executable, '-B', 'tools/exp02/run.py', '--task', task.name, 'run', name],
               task / f'{name}.run.log')
        events = states(task, name)
    if events[-1]['state'] != 'QUALIFIED_WINDOW':
        raise RuntimeError(f"{name}: {events[-1]['state']}, retained for review")
    audit = task / 'audit' / f'{name}.json'
    if not audit.exists():
        invoke([sys.executable, '-B', 'tools/tb_compare/audit.py', run.relative(task / name)],
               task / f'{name}.audit.log')
    row = read(audit)
    if (not row['full_window'] or row['session'] != slot['session'] or row['totals']['decisions'] != 23
            or row['variant'] != slot['assignment_variant'] or row['frontier_variant'] != slot['frontier_variant']):
        raise ValueError(f'{name}: full window or treatment mismatch')
    contact = row['contact']
    raw_count = raw_ros_contacts(task / 'observe' / f'{name}.jsonl')
    positive = bool(raw_count or contact['native'] or any(k != 'ground' and n for k,n in contact['ros'].items()))
    record(task, slot, 'AUDITED', audit=run.relative(audit), T95_s=row['coverage']['T95_s'],
           coverage_last=row['coverage']['coverage_last'], ros_qualified=contact['ros_qualified'],
           native_qualified=contact['native_qualified'], raw_ros_contacts=raw_count, positive_contact=positive)
    if positive or any(row['robots'][n]['motion_m'] <= 0 for n in ('tb1', 'tb2', 'tb3')):
        raise RuntimeError(f'{name}: observed contact or missing motion, pause for review')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', default='tbcmp15')
    actions = parser.add_subparsers(dest='action', required=True)
    for action in ('preview', 'plan', 'seal'):
        actions.add_parser(action)
    dispatch = actions.add_parser('run')
    dispatch.add_argument('--limit', type=int, default=1)
    for action in ('retry', 'review-skip'):
        review_parser = actions.add_parser(action)
        review_parser.add_argument('identity')
        review_parser.add_argument('--reason', required=True)
    args = parser.parse_args()
    if not re.fullmatch('tb[a-z0-9-]{1,10}', args.task):
        parser.error('Use a short task ID starting with tb')
    task = REPO / 'local-runs' / args.task
    manifest = schedule(args.task)
    if args.action == 'preview':
        return print(json.dumps(manifest))
    if args.action == 'plan':
        return plan(task, manifest)
    with (task / 'batch.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if read(task / 'plan.json') != manifest:
            raise ValueError('Registered Waffle schedule changed')
        slots = manifest['slots']
        if args.action == 'seal':
            for slot in slots:
                slot = active_slot(task, slot)
                if not (task / 'prepared' / (slot['identity'] + '.json')).exists():
                    prepare(task, slot)
            return
        progress = task / 'progress.jsonl'
        done = lines(progress) if progress.exists() else []
        for j, entry in enumerate(done):
            slot = active_slot(task, slots[j])
            if (entry['identity'] != slot['identity'] or entry['session'] != slot['session']
                    or entry['state'] not in ('AUDITED', 'REVIEWED_SKIP')):
                raise ValueError('Progress differs from scheduled prefix')
        pending = slots[len(done):]
        if not pending:
            return
        if args.action in ('retry', 'review-skip'):
            return review(task, active_slot(task, pending[0]), args)
        if args.limit < 1:
            parser.error('--limit must be positive')
        stopping = False

        def stop(signum, frame):
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        for slot in pending[:args.limit]:
            if stopping:
                break
            execute(task, active_slot(task, slot))


if __name__ == '__main__':
    main()
