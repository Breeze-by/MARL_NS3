"""Run the released Waffle baseline, then archive only verified T98 successes."""
import argparse
import fcntl
import json
import re
import sys
from unittest.mock import patch

from . import baseline
from .baseline import REPO, base, read, run, schedule as released_schedule


POLICY = 'verified-zstd-v1'


def schedule(*args, **kwargs):
    # The original planner binds plan.json into every prepared order. The
    # original entrypoint and every archived source binding remain untouched.
    return dict(released_schedule(*args, **kwargs), post_run_archive=POLICY)


def eligible(task, slot):
    from .audit import qualifies, validate_exit

    name, session = slot['identity'], slot['session']
    events = [r for r in base.lines(task/'progress.jsonl') if r['slot'] == name]
    if len(events) != 1:
        raise ValueError('Expected one completed progress record')
    entry = events[0]
    audit = task/'audit'/f'{name}.json'
    if (entry['state'] != 'AUDITED' or entry['baseline'] != baseline.BASELINE
            or entry['identity'] != name or entry['session'] != session
            or entry['audit'] != run.relative(audit) or entry['status'] != 'reached'
            or entry['positive_contact'] is not False or entry['observer_returncode'] != 0
            or entry['native_observer_returncode'] not in (0,None)
            or not all(entry[k] is True for k in ('observed_window_qualified','ros_qualified','native_qualified'))):
        return False
    row = read(audit)
    if (row['case'] != name or row['session'] != session or not row['observed_window_qualified']
            or row['coverage']['status'] != 'reached' or row['coverage']['T98_s'] is None
            or not all(row['contact'][k] is True for k in ('ros_qualified','native_qualified'))
            or not row['runtime']['native_shutdown']
            or not qualifies(row,row['positive_contact'],row['coverage']['status'])):
        return False

    # Reuse the existing ownership, copy and exit checks, including the
    # separate STOPPED_WITH_CLOSURE proof used on an early T98.
    order = read(task/'prepared'/f'{name}.json')
    case = task/name
    proof = read(task/'post-exit'/name/'proof.json')
    if order['slot']['case_relative_repo'] != run.relative(case) or order['slot']['session_id'] != session:
        raise ValueError('Case or session does not match the sealed order')
    run.run_batch.verify_post_exit(proof,order['slot'])
    validate_exit(proof,base.states(task,name),read(case/'result.json'),
                  read(task/f'{name}.host-exit.json'),read(task/f'{name}.network-integrity.json'))
    return True


def bag_files(bag):
    """Only a closed SQLite bag. Leave unknown layouts and lock files alone."""
    import yaml

    metadata = bag/'metadata.yaml'
    if bag.resolve() != bag or not metadata.is_file() or metadata.is_symlink():
        return []
    info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    shards = info['relative_file_paths']
    if (info['storage_identifier'] != 'sqlite3' or info['compression_format']
            or [f['path'] for f in info['files']] != shards
            or not all(re.fullmatch(r'bag_[0-9]+\.db3',name) for name in shards)):
        return []
    allowed = {'metadata.yaml', *shards, *(name+'.zst' for name in shards)}
    if any(p.name not in allowed or p.is_symlink() for p in bag.iterdir()):
        return []
    return [bag/name for name in shards]


def candidates(task, name, manifest):
    case = task/name
    paths = [case/'network-gateway.json',case/'ros-delay-queue.json',case/'source-observer-takes.jsonl',
             case/'endpoints/central/controller/consumer-trace.jsonl',task/'observe'/f'{name}.jsonl',
             *bag_files(case/'bag')]
    bound = set()
    for slot in manifest['slots']:
        ready = read(task/'prepared'/f"{slot['identity']}.json")['ready']
        bound.update(ready['exp02']['source_bindings'])
        bound.update(ready['coordination_variant']['source_sha256'])
    protected = {(REPO/p).resolve() for p in bound if p.startswith(run.relative(task)+'/')}
    return [p for p in paths if p.resolve() == p and p.is_file() and p.stat().st_nlink == 1
            and p not in protected]


def report(task, slot, state, **fields):
    status = task/'archive-status.jsonl'
    if status.is_symlink() or (status.exists() and (not status.is_file() or status.stat().st_nlink != 1)):
        raise OSError('Expected a single regular archive status log')
    entry = run.run_batch.append(status,slot['identity'],state,session=slot['session'],**fields)
    print(json.dumps(entry,ensure_ascii=False),flush=True)


def finish(task, slot, keep_raw=False):
    name = slot['identity']
    journal = task/f'{name}.archive.jsonl'
    try:
        if keep_raw or not eligible(task,slot):
            report(task,slot,'RAW_KEPT' if keep_raw else 'NOT_ELIGIBLE')
            return
        from tools.run_archive import archive_files
        manifest = read(task/'plan.json')
        bindings = read(task/'ready'/f'{name}.json')['exp02']['source_bindings']
        if (manifest.get('post_run_archive') != POLICY or journal.is_symlink()
                or bindings[run.relative(task/'plan.json')] != run.digest(task/'plan.json')):
            raise ValueError('Missing or changed archive policy or linked archive journal')
        result = archive_files(candidates(task,name,manifest),journal)
        if result['counts'].get('exists'):
            report(task,slot,'ARCHIVE_CONFLICT',journal=run.relative(journal),result=result)
            print(f'{name}: Existing archive(s) left untouched. Conflicting originals retained.',
                  file=sys.stderr)
            raise SystemExit(3)
        report(task,slot,'ARCHIVE_COMPLETE',journal=run.relative(journal),result=result)
    except Exception as error:
        # A post-run storage error must never rewrite scientific progress or
        # trigger another launch. Stop the batch before starting another slot.
        print(f'{name}: ARCHIVE_FAILED ({error}). Retry storage only with '
              f'python3 -B -m tools.tb_t98 --task {task.name} archive {name}',file=sys.stderr)
        try:
            report(task,slot,'ARCHIVE_FAILED',journal=run.relative(journal),error=str(error))
        except OSError as log_error:
            print(f'Cannot write archive status: {log_error}',file=sys.stderr)
        raise SystemExit(3) from error


def managed_task(parser, name):
    if not re.fullmatch('tb[a-z0-9-]{1,10}',name):
        parser.error('Expected a short Waffle task name')
    task = REPO/'local-runs'/name
    if task.resolve() != task:
        parser.error('Linked Waffle task directory')
    manifest = read(task/'plan.json')
    if manifest.get('post_run_archive') != POLICY:
        parser.error('No managed storage policy. Use the original entry for historical orders.')
    return task, manifest


def retry():
    parser = argparse.ArgumentParser(description='Archive one completed case without launching anything.')
    parser.add_argument('--task',required=True)
    parser.add_argument('command',choices=('archive',))
    parser.add_argument('case')
    args = parser.parse_args()
    task, manifest = managed_task(parser,args.task)
    expected = schedule(task.name,[(s['identity'],s['physics_seed'],s['session'])
                                  for s in manifest['slots']],manifest['decision_period_s'])
    if manifest != expected:
        parser.error('Unrecognized Waffle order')
    slot = next((s for s in manifest['slots'] if s['identity']==args.case),None)
    if slot is None:
        parser.error('Expected one case ID from this task')
    with (task/'batch.lock').open('r') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        finish(task,slot)


def main():
    if 'archive' in sys.argv[1:]:
        return retry()
    parser = argparse.ArgumentParser(add_help=False,allow_abbrev=False)
    parser.add_argument('--keep-raw',action='store_true')
    options, args = parser.parse_known_args()
    if '--help' in args or '-h' in args:
        print('Managed storage: run [--limit N] [--keep-raw] or archive CASE for storage only.')
    elif 'run' in args:
        parser.add_argument('--task',required=True)
        managed_task(parser,parser.parse_known_args(args)[0].task)
    elif options.keep_raw:
        parser.error('--keep-raw applies to run only')

    execute = baseline.execute
    def after_audit(task, slot):
        execute(task,slot)
        finish(task,slot,options.keep_raw)

    with (patch.object(sys,'argv',[sys.argv[0],*args]),
          patch.multiple(baseline,schedule=schedule,execute=after_audit)):
        baseline.main()


if __name__ == '__main__':
    main()
