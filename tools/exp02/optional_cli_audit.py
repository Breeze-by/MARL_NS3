"""Replay the archived A0 closure gates for a consistent zero-match CLI scan.

Pass one or more physical case directories. The CLI writes JSON to stdout.
The auxiliary verdict leaves the original status, proof and RAM untouched.
"""

import argparse
import inspect
import json
from pathlib import Path
import sys


REPO = Path(__file__).resolve().parents[2]
VERIFIER = REPO / 'local-runs/q418/post_case.py'
ANCHOR = "and cleanup['target_process_exited'] is True and controlled['remaining_owned_groups']==[]"
REPLACEMENT = ANCHOR.replace("cleanup['target_process_exited'] is True",
                             'archived_zero_match(case, slot, ready, cleanup)')
ORIGINAL_ERROR = 'Actual owner/safe-stop/closure/copy evidence failed; do not analyze or release RAM'
CLOSURE_GATES = ('all_owners_writers_gone', 'original_safe_stop', 'owned_requests_closed',
                 'copy_complete', 'disk_raw_retained')


def load(path):
    return json.loads(path.read_text())


def validate_archive(case, slot, ready, host, before, result):
    network = ready['network']
    if (host['cli_daemon_cleanup'] != result or before != {k: result[k] for k in before}
            or result['case'] != str(case) or slot['session_id'] != network['session_id']
            or result['session_id'] != network['session_id']
            or result['domain_id'] != network['domain_R'] or network['domain_R'] != 92
            or slot['physical_path'] != 'A0' or network['ros_delay']['condition'] != 'A0'
            or before['matches'] != [] or before['signals'] != []
            or 'target_process_exited' in before or result['target_process_exited'] is not None
            or result['exit_code'] is not None or result['cleanup_pass'] is not True
            or result['all_recorded_pids_gone'] is not True or result['no_TERM_or_KILL'] is not True
            or not before['start_utc'] <= result['end_utc'] or 'error' in result):
        raise ValueError('Case is outside the consistent archived A0 zero-match CLI scope')


def audit(case, post, source):
    batch, name = case.parent, case.name
    daemon = batch / f'{name}.cli-daemon-cleanup'
    paths = dict(prepared=batch/'prepared'/f'{name}.json', ready=batch/'ready'/f'{name}.json',
                 daemon_before=daemon/'before.json', daemon_result=daemon/'result.json',
                 host_exit=batch/f'{name}.host-exit.json', run_result=case/'result.json',
                 network_result=batch/f'{name}.network'/'result.json',
                 network_integrity=batch/f'{name}.network-integrity.json',
                 runner_journal=batch/'execution.jsonl', runtime_events=case/'events.jsonl',
                 recorded_processes=case/'owned_processes.jsonl')
    plan, ready, host = (load(paths[key]) for key in ('prepared', 'ready', 'host_exit'))
    slot = plan['slot']
    if (slot['id'] != name or REPO/slot['case_relative_repo'] != case
            or REPO/slot['ready_relative_repo'] != paths['ready']
            or ready['case_relative_phase'] != slot['case_relative_repo']):
        raise ValueError('Case, plan and released READY identities disagree')
    paths['original_proof'] = REPO / slot['post_exit_proof_relative_repo']
    journal = [row for row in post.lines(paths['runner_journal']) if row['slot'] == name]
    closure = journal[-1]
    if (closure['state'] != 'UNQUALIFIED_PRESERVED'
            or closure.get('error') != repr(RuntimeError(ORIGINAL_ERROR))
            or paths['original_proof'].exists()):
        raise ValueError('Expected the original preserved closure rejection and no original proof')
    before, result = (load(paths[key]) for key in ('daemon_before', 'daemon_result'))
    validate_archive(case, slot, ready, host, before, result)

    captured = []

    def capture(path, proof):
        if path != paths['original_proof'] or captured:
            raise RuntimeError('Unexpected proof writer call')
        captured.append(proof)

    def archived_zero_match(current_case, current_slot, current_ready, cleanup):
        return (current_case == case and current_slot is slot and current_ready is ready
                and cleanup == result)

    namespace = dict(vars(post), save=capture, archived_zero_match=archived_zero_match)
    output = paths['original_proof']
    exec(compile(source, str(VERIFIER), 'exec'), namespace)
    try:
        namespace['verify'](plan, slot, ready, output, REPO)
    except RuntimeError as error:
        if str(error) != ORIGINAL_ERROR or captured:
            raise
        original_rejection = str(error)
    else:
        raise ValueError('Original verifier did not reproduce the archived rejection')

    exec(compile(source.replace(ANCHOR, REPLACEMENT, 1), str(VERIFIER), 'exec'), namespace)
    proof = namespace['verify'](plan, slot, ready, output, REPO)
    if len(captured) != 1 or captured[0] is not proof:
        raise RuntimeError('Expected one in-memory proof payload')
    post.run_batch.verify_post_exit(proof, slot)

    run, hub = (load(paths[key]) for key in ('run_result', 'network_result'))
    ownership = run['final_request_ownership']
    copied = hub['native_evidence_storage']
    gates = {k: proof['engineering_checks'][k] for k in post.run_batch.ENGINEERING_GATES}
    host_exits = [row for row in journal if row['state'] == 'HOST_EXITED']
    host_exit = host_exits[-1] if host_exits else None
    passed = (bool(host_exit and host_exit['returncode'] == 0)
              and proof['original_run_stop_network_qualification'] is True
              and all(v is True for v in gates.values()))
    return dict(case=slot['case_relative_repo'], provenance={k: str(v.relative_to(REPO)) for k, v in paths.items()},
                original=dict(closure=closure, replay_error=original_rejection, proof_present=False,
                              engineering_checks_emitted=False, host_exit=host_exit),
                archived_scan=dict(status='NO_MATCH_AT_ARCHIVED_SCAN', session_id=result['session_id'],
                    domain_id=result['domain_id'], start_utc=result['start_utc'], end_utc=result['end_utc'],
                    matches=result['matches'], signals=result['signals'],
                    target_process_exited=result['target_process_exited'], cleanup_pass=result['cleanup_pass'],
                    recorded_pids_gone=result['all_recorded_pids_gone'],
                    recorded_pid_count=len(result['original_recorded_pids'])),
                auxiliary=dict(pass_=passed, applies_to_original_status=False,
                    closure_gates={k: proof[k] for k in CLOSURE_GATES}, engineering_gates=gates,
                    run_stop_network_window_predicate=proof['original_run_stop_network_qualification'],
                    actual_window=proof['actual_window'], actual_attempt_count=proof['actual_attempt_count'],
                    startup_initialization=proof['startup_initialization']['pass_'],
                    decision_boundary_barrier=proof['decision_boundary_barrier']['pass_']),
                observed=dict(end_reason=run['end_reason'], run_integrity=run['run_integrity'],
                    observed_stop=run['observed_stop'], lifecycle_pause_healthy=run['lifecycle_pause_healthy'],
                    authority_stopped=ownership['authority_stopped'], request_count=ownership['requests'],
                    owned_uuid_counts={robot: len(ids) for robot, ids in ownership['owned_goals'].items()},
                    unresolved_requests=ownership['unresolved_requests'],
                    unterminated_uuids=ownership['unterminated_UUIDs'], record_errors=ownership['record_errors'],
                    hub_exit=host['hub_exit'], runner_exit=host['runner_exit'], native_exit=hub['native_exit'],
                    clock_integrity=host['controlled_time']['integrity'],
                    remaining_owned_groups=host['controlled_time']['remaining_owned_groups'],
                    native_copy_bytes=dict(source=copied['source_bytes'], copied=copied['copied_bytes'])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+', help='physical case directories')
    args = parser.parse_args()
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(VERIFIER.parent))
    import post_case as post

    if Path(post.__file__).resolve() != VERIFIER:
        raise RuntimeError('Unexpected archived verifier import')
    source = inspect.getsource(post.verify)
    if source.count(ANCHOR) != 1 or source.count("cleanup['target_process_exited']") != 1:
        raise RuntimeError('Archived verifier does not match the reviewed daemon predicate seam')
    rows = []
    for directory in args.cases:
        case = directory.resolve()
        try:
            if not case.is_dir() or not case.is_relative_to(REPO/'local-runs'):
                raise ValueError('Expected an archived case under local-runs')
            rows.append(audit(case, post, source))
        except (OSError, KeyError, IndexError, ValueError, RuntimeError) as error:
            rows.append(dict(case=str(case), auxiliary=dict(pass_=False, applies_to_original_status=False),
                             error=f'{type(error).__name__}: {error}'))
    payload = dict(schema='exp02-optional-cli-audit-v1',
        verifier=str(VERIFIER.relative_to(REPO)), cleanup_source='net01/cli_daemon_cleanup.py',
        scan_scope=('One archived post-run /proc identity scan, represented by both cleanup files. '
                    'It targets the host UID and exact ROS CLI argv, case/session/domain/RMW markers '
                    'visible at scan time. It cannot establish earlier absence, other process identities '
                    'or processes outside /proc visibility.'),
        audit_scope=('Substitute only the daemon target-exited predicate for validated zero-match archives. '
                     'Both verifier invocations capture proof in memory. Original qualification, '
                     'contact-stream scope and RAM release remain governed by their original records.'),
        cases=rows)
    print(json.dumps(payload, indent=2, allow_nan=False))
    return 0 if all(row['auxiliary']['pass_'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
