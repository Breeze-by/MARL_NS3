#!/usr/bin/env python3
"""Prepare or explicitly dispatch the named A0 coordinator-timeout successor."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import smoke
from smoke import JOURNAL, PLAN, REPO, TASK, digest, post_case, rel, run_batch, utc

IDENTITY = 'a0s'
SESSION = 2026120765
RESERVE = TASK / 'reserves' / IDENTITY
RESERVE_PLAN = RESERVE / 'PLAN.json'
FAILURE = RESERVE / 'startup-fault.json'
TIMEOUT = "TimeoutError('Controlled sidecar startup exceeded existing IPC startup bound: coordinator')"


def startup_fault(original):
    case = REPO / original['case_relative_repo']
    host_path = case.with_suffix('.host-exit.json')
    control = case.with_suffix('.time-control')
    owners_path = control / 'owned.jsonl'
    info_path = control / 'coordinator.bwrap-info.json'
    exit_path = control / 'process-exit.json'
    host, info, exit_record = (post_case.read(path) for path in (host_path, info_path, exit_path))
    owner, = post_case.lines(owners_path)
    journal = [row for row in post_case.lines(JOURNAL) if row['slot'] == original['id']]
    end, = [row for row in journal if row['state'] == 'HOST_EXITED']
    start, = [row for row in journal if row['state'] == 'HOST_STARTED']
    cleanup = host['cli_daemon_cleanup']
    no_dispatch = (case, REPO / original['network_relative_repo'], REPO / original['socket_relative_repo'],
                   Path(original['native_evidence_ram']), case.with_suffix('.native-load.json'),
                   case.with_suffix('.native.log'), case.with_suffix('.admission-used.json'))
    ack = control / 'ack.sock'
    if (original['id'] != 'a0' or original['physical_path'] != 'A0' or end['returncode'] == 0
            or journal[-1]['state'] != 'ENGINEERING_BLOCK_STOP_ROOT_REVIEW'
            or host['error'] != TIMEOUT or host['runner_exit'] is not None or 'hub_exit' in host
            or host['controller_exit']['started'] is not False or exit_record != host['controlled_time']
            or owner['role'] != 'coordinator' or set(exit_record['exits']) != {'coordinator'}
            or exit_record['coordinator_final'] is not None or any(exit_record['saved_clocks'].values())
            or cleanup['case'] != str(case) or cleanup['session_id'] != original['session_id']
            or cleanup['cleanup_pass'] is not True or cleanup['all_recorded_pids_gone'] is not True
            or cleanup['matches'] or owner['pid'] not in cleanup['original_recorded_pids']
            or any(path.exists() or path.is_symlink() for path in no_dispatch)
            or case.with_suffix('.hub.log').stat().st_size != 0 or not ack.is_socket()):
        raise RuntimeError('Original failure does not match the recorded pre-Hub coordinator timeout.')

    pids = sorted({start['pid'], owner['pid'], info['child-pid'], *cleanup['original_recorded_pids']})
    if any((Path('/proc') / str(pid)).exists() for pid in pids):
        raise RuntimeError('An original host or coordinator PID still exists.')
    try:
        os.killpg(owner['pgid'], 0)
    except ProcessLookupError:
        pass
    else:
        raise RuntimeError('The original coordinator process group still exists.')
    ack_names = {str(ack), '/mnt/' + rel(ack)}
    if any(line.split()[-1] in ack_names for line in Path('/proc/net/unix').read_text().splitlines()):
        raise RuntimeError('The original ACK socket still has a live owner.')
    return dict(original_physical_case='a0', successor_physical_case=IDENTITY, pre_autonomy=True,
                original_host_error=host['error'], journal=rel(JOURNAL), original_host_exit=rel(host_path),
                original_sidecar_owners=rel(owners_path), original_sidecar_info=rel(info_path),
                original_sidecar_exit=rel(exit_path), original_ack_socket_retained=rel(ack),
                immediate_remaining_groups=exit_record['remaining_owned_groups'], verified_gone_pids=pids,
                verified_gone_pgid=owner['pgid'], original_physics_seed=original['physics_seed'],
                original_native_seed=original['native_rng_seed'], original_native_run=original['native_rng_run'])


def prepare(plan, original):
    evidence = startup_fault(original)
    template = REPO / original['prepared_relative_repo']
    if digest(template) != original['prepared_sha256']:
        raise RuntimeError('Original A0 READY template changed.')
    ready = post_case.read(template)
    sources = ready['coordination_variant']['source_sha256']
    original_shim = TASK / 'shim'
    for name in ('bwrap', 'scope.py', 'python3', 'ros2'):
        path = original_shim / name
        if digest(path) != sources[rel(path)]:
            raise RuntimeError(f'Original task shim changed: {name}')
    shim = RESERVE / 'shim'
    shim.mkdir(parents=True, exist_ok=False)
    for name in ('python3', 'ros2'):
        shutil.copy2(original_shim / name, shim / name)
    # Reuse the exact entrypoint routing and change only where the shim resolves the plan.
    bwrap = (original_shim / 'bwrap').read_text().replace('/mnt/' + rel(original_shim), '/mnt/' + rel(shim))
    (shim / 'bwrap').write_text(bwrap)
    (shim / 'bwrap').chmod(0o755)
    scope = (original_shim / 'scope.py').read_text().replace('parents[1]', 'parents[3]', 1)
    (shim / 'scope.py').write_text(scope.replace("TASK / 'PLAN.json'", "TASK / 'reserves/a0s/PLAN.json'"))

    prefix = rel(TASK / IDENTITY)
    socket = rel(TASK / 'i' / f'{IDENTITY}.sock')
    ram = f'/dev/shm/{TASK.name}-{IDENTITY}'
    output = TASK / 'post-exit' / IDENTITY
    prepared = TASK / 'prepared' / f'{IDENTITY}.json'
    ready['network'].update(label=f'{TASK.name}-h02-A0-successor', session_id=SESSION,
                            socket_relative_repo=socket, socket_container='/mnt/' + socket,
                            hub_output_relative_repo=prefix + '.network', native_evidence_ram=ram)
    ready.update(physical_case_id=IDENTITY, case_relative_phase=prefix, protocol_relative_phase=rel(RESERVE_PLAN),
                 ready_generated_utc=utc(), setup_predecessor='a0')
    ready['evaluation']['output_relative_repo'] = rel(output / 'T95')
    sources.update({rel(path): digest(path) for path in shim.iterdir()})
    runner = Path(__file__).resolve()
    ready['offline_method_sha256_relative_repo'][rel(runner)] = digest(runner)
    post_case.save(prepared, ready)
    post_case.save(FAILURE, dict(evidence, checked_utc=utc()))
    slot = dict(original, id=IDENTITY, physical_case_id=IDENTITY, setup_predecessor='a0',
                amendment_relative_repo=rel(FAILURE), session_id=SESSION, case_relative_repo=prefix,
                network_relative_repo=prefix + '.network', socket_relative_repo=socket,
                socket_container='/mnt/' + socket, native_evidence_ram=ram, prepared_relative_repo=rel(prepared),
                prepared_sha256=digest(prepared), ready_relative_repo=rel(TASK / 'ready' / f'{IDENTITY}.json'),
                post_exit_proof_relative_repo=rel(output / 'proof.json'),
                classified_result_relative_repo=rel(output / 'result.json'), row_result_relative_repo=rel(output / 'row.json'),
                coverage_series_relative_repo=rel(output / 'T95/central_merged.csv'),
                transport_evidence_relative_repo=rel(output / 'delivery.json'),
                navigation_transport_relative_repo=rel(output / 'navigation-transport.json'),
                runtime_witness_relative_repo=rel(output / 'runtime-witness.json'),
                trajectory_relative_repo=prefix + '/trajectories.csv')
    amendment = dict(original_plan_relative_repo=rel(PLAN), original_plan_sha256=digest(PLAN),
                     startup_fault_relative_repo=rel(FAILURE), original_a0_attempt=original)
    post_case.save(RESERVE_PLAN, dict(plan, slots=[slot], formal_target=1, successor_amendment=amendment))
    post_case.save(TASK / 'RESULTS_PLAN.json', dict(plan, successor_amendment=amendment,
                   slots=[slot if row['id'] == original['id'] else row for row in plan['slots']]))
    print(json.dumps(dict(prepared=IDENTITY, logical_slot='a0', processes_started=0)), flush=True)


def preflight(plan, slot):
    amendment = plan['successor_amendment']
    if digest(PLAN) != amendment['original_plan_sha256']:
        raise RuntimeError('Original four-arm plan changed.')
    startup_fault(amendment['original_a0_attempt'])
    if IDENTITY in run_batch.prior_states(JOURNAL):
        raise RuntimeError('The named A0 successor has already been attempted.')
    return smoke.preflight(plan, slot)


def run(plan, slot):
    ready = preflight(plan, slot)
    ready.update(status='RELEASED_STAGE_V2_TRANSPORT', **dict.fromkeys(smoke.AUTHORIZATION, True),
                 dispatch_after_overall_batch_START=True,
                 root_review=dict(scope='Main-coordinated same-seed retry after pre-Hub coordinator timeout', issued_utc=utc()))
    ready_path = REPO / slot['ready_relative_repo']
    post_case.save(ready_path, ready)
    run_batch.append(JOURNAL, IDENTITY, 'CLAIMED', ready=rel(ready_path), setup_predecessor='a0')
    argv = [sys.executable, '-B', 'net01e/followup01/production_host.py', '--ready', str(ready_path)]
    run_batch.append(JOURNAL, IDENTITY, 'HOST_DISPATCH', argv=argv)
    environment = dict(os.environ, STAGE_V2_TRANSPORT_ARM=IDENTITY, PATH=f"{RESERVE / 'shim'}:{os.environ['PATH']}")
    with (TASK / 'driver-logs' / f'{IDENTITY}.host.log').open('xb') as stream:
        with subprocess.Popen(argv, cwd=REPO, env=environment, stdin=subprocess.DEVNULL,
                              stdout=stream, stderr=subprocess.STDOUT) as child:
            run_batch.append(JOURNAL, IDENTITY, 'HOST_STARTED', pid=child.pid)
            status = child.wait()
    run_batch.append(JOURNAL, IDENTITY, 'HOST_EXITED', returncode=status)
    try:
        smoke.postprocess(plan, slot, ready, status)
    except Exception as error:
        run_batch.append(JOURNAL, IDENTITY, 'ENGINEERING_BLOCK_STOP_ROOT_REVIEW', error=repr(error))
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'preflight', 'run'))
    action = parser.parse_args().action
    with (TASK / 'execution.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if action == 'prepare':
            plan = post_case.read(PLAN)
            original, = [row for row in plan['slots'] if row['id'] == 'a0']
            return prepare(plan, original)
        plan = post_case.read(RESERVE_PLAN)
        slot, = plan['slots']
        if action == 'preflight':
            preflight(plan, slot)
            print(json.dumps(dict(preflight_pass=True, slot=IDENTITY, processes_started=0)), flush=True)
            return
        run(plan, slot)


if __name__ == '__main__':
    main()
