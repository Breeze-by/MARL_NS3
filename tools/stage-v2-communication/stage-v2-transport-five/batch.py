#!/usr/bin/env python3
"""Preregister and run the serial 20-slot stage-v2 transport extension."""

import argparse
from collections import Counter
import fcntl
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys

TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
SMOKE = TASK.parent / 'stage-v2-transport'
PLAN = TASK / 'PLAN.json'
RESULTS = TASK / 'RESULTS_PLAN.json'
JOURNAL = TASK / 'execution.jsonl'
sys.path.insert(0, str(SMOKE))
import smoke
from smoke import digest, post_case, run_batch, transport_preflight, utc
from four_arm import ARMS, WILLIAMS

BATCH_SEED = 2026120801
SESSION_BASE = 2026120840
ORDERS = [tuple(ARMS[i] for i in row) for row in WILLIAMS] + [ARMS]
SHIM_NAMES = ('bwrap', 'python3', 'ros2', 'scope.py')


def rel(path):
    return str(path.relative_to(REPO))


def journal(identity, state, **fields):
    row = run_batch.append(JOURNAL, identity, state, **fields)
    print(json.dumps(row), flush=True)


def verify_hashes(bindings):
    for name, expected in bindings.items():
        if digest(REPO / name) != expected:
            raise RuntimeError(f'Bound input changed: {name}')


def prepare_shims():
    shim = TASK / 'shim'
    shim.mkdir(exist_ok=True)
    for name in SHIM_NAMES:
        original = SMOKE / 'shim' / name
        target = shim / name
        if name in ('python3', 'ros2'):
            shutil.copy2(original, target)
        else:
            source = original.read_text()
            if name == 'bwrap':
                before = '/mnt/' + rel(SMOKE / 'shim')
                after = '/mnt/' + rel(shim)
            else:
                before = "slot for slot in plan['slots'] if slot['id'] == identity"
                after = "slot for slot in plan['slots'] + plan['named_retries'] if slot['id'] == identity"
            if source.count(before) != 1:
                raise RuntimeError(f'Unexpected historical shim: {name}')
            target.write_text(source.replace(before, after))
            target.chmod(original.stat().st_mode)
    return {rel(shim / name): digest(shim / name) for name in SHIM_NAMES}


def attempt(original, template, scene, seeds, identity, session, shim_hashes, source_hashes):
    ready = post_case.read(template)
    prefix = rel(TASK / identity)
    socket = rel(TASK / 'i' / (identity + '.sock'))
    ram = f'/dev/shm/{TASK.name}-{identity}'
    output = TASK / 'post-exit' / identity
    prepared = TASK / 'prepared' / (identity + '.json')
    network = ready['network']
    ordinal = original['slot']
    logical = f'f{ordinal:02}'
    network.update(label=f'{TASK.name}-{identity}-{original["experiment_condition"]}',
                   session_id=session, native_rng_seed=seeds['network_seed'],
                   native_rng_run=seeds['native_rng_run'], socket_relative_repo=socket,
                   socket_container='/mnt/' + socket, hub_output_relative_repo=prefix + '.network',
                   native_evidence_ram=ram)
    ready.update(protocol_relative_phase=rel(PLAN), case_relative_phase=prefix,
                 scene_relative_phase=rel(scene), scene_sha256=digest(scene), fixed_seeds=seeds,
                 seed_block=original['block'], physical_case_id=identity, logical_slot=logical,
                 trial_slot=ordinal, comparison_slot=ordinal, comparison_group=TASK.name,
                 cohort=TASK.name, ready_generated_utc=utc(),
                 purpose='Formal paired stage-v2 transport extension on Rooms6101-Wide-v1',
                 formal_checkpoint={'scope': 'Preregistered serial four-transport extension'})
    if identity != logical:
        ready['setup_predecessor'] = logical
    ready['coordination_variant']['source_sha256'].update(shim_hashes)
    ready['offline_method_sha256_relative_repo'].update(source_hashes)
    ready['evaluation']['output_relative_repo'] = rel(output / 'T95')
    post_case.save(prepared, ready)
    return dict(original, id=identity, logical_slot=logical, physical_case_id=identity,
                smoke_template_relative_repo=rel(template), session_id=session, physics_seed=seeds['physics_seed'],
                native_rng_seed=seeds['network_seed'], native_rng_run=seeds['native_rng_run'],
                scene_relative_repo=rel(scene), case_relative_repo=prefix,
                network_relative_repo=prefix + '.network', socket_relative_repo=socket,
                socket_container='/mnt/' + socket, native_evidence_ram=ram,
                prepared_relative_repo=rel(prepared), prepared_sha256=digest(prepared),
                ready_relative_repo=rel(TASK / 'ready' / (identity + '.json')),
                post_exit_proof_relative_repo=rel(output / 'proof.json'),
                classified_result_relative_repo=rel(output / 'result.json'),
                row_result_relative_repo=rel(output / 'row.json'),
                coverage_series_relative_repo=rel(output / 'T95/central_merged.csv'),
                transport_evidence_relative_repo=rel(output / 'delivery.json'),
                navigation_transport_relative_repo=rel(output / 'navigation-transport.json'),
                runtime_witness_relative_repo=rel(output / 'runtime-witness.json'),
                trajectory_relative_repo=prefix + '/trajectories.csv')


def prepare():
    for name in ('scenes', 'prepared', 'ready', 'i', 'driver-logs', 'post-exit'):
        (TASK / name).mkdir(exist_ok=True)
    old = post_case.read(SMOKE / 'PLAN.json')
    original = {slot['experiment_condition']: slot for slot in old['slots']}
    source_scene = SMOKE / 'scenes/h02.json'
    baseline = post_case.read(source_scene)
    shim_hashes = prepare_shims()
    method_hashes = {rel(Path(__file__).resolve()): digest(Path(__file__))}
    bindings = dict(method_hashes, **shim_hashes)
    for arm in ARMS:
        source = original[arm]
        template = REPO / source['prepared_relative_repo']
        verify_hashes({rel(template): source['prepared_sha256']})
        ready = post_case.read(template)
        verify_hashes({rel(source_scene): ready['scene_sha256']})
        for group in (ready['coordination_variant']['source_sha256'],
                      ready['offline_method_sha256_relative_repo']):
            verify_hashes(group)
            bindings.update(group)
        bindings[rel(template)] = source['prepared_sha256']
    bindings.update({rel(p): digest(p) for p in (SMOKE / 'PLAN.json', source_scene)})

    historical_seeds = set()
    historical_sessions = set()
    for path in TASK.parent.glob('*/ready/*.json'):
        ready = post_case.read(path)
        fixed = ready.get('fixed_seeds', {})
        historical_seeds.update(fixed.get(key) for key in ('physics_seed', 'network_seed'))
        historical_sessions.add(ready.get('network', {}).get('session_id'))
    values = random.Random(BATCH_SEED).sample(range(1, 2**31), 10)
    if historical_seeds.intersection(values) or historical_sessions.intersection(range(SESSION_BASE + 1, SESSION_BASE + 41)):
        raise RuntimeError('Preregistered seed or session collides with a historical READY.')
    if Counter(pair for order in ORDERS[:4] for pair in zip(order, order[1:])) != Counter(
            (a, b) for a in ARMS for b in ARMS if a != b):
        raise RuntimeError('Invalid Williams square.')

    slots, retries, blocks = [], [], []
    for block, order in enumerate(ORDERS, 1):
        physics, native = values[2*block-2:2*block]
        seeds = dict(physics_seed=physics, network_seed=native, native_rng_run=1)
        scene = TASK / 'scenes' / f'b{block}.json'
        post_case.save(scene, dict(baseline, physics_seed=physics))
        blocks.append(dict(block=block, order=order, scene_relative_repo=rel(scene),
                           scene_sha256=digest(scene), **seeds))
        for position, arm in enumerate(order, 1):
            ordinal = len(slots) + 1
            entry = dict(original[arm], slot=ordinal, block=block, within_block_position=position,
                         scene_source_relative_repo=rel(source_scene))
            template = REPO / entry['prepared_relative_repo']
            slots.append(attempt(entry, template, scene, seeds, f'f{ordinal:02}',
                                 SESSION_BASE + ordinal, shim_hashes, method_hashes))
            retries.append(attempt(dict(entry, setup_predecessor=f'f{ordinal:02}'), template,
                                   scene, seeds, f'r{ordinal:02}', SESSION_BASE + 20 + ordinal,
                                   shim_hashes, method_hashes))

    plan = dict(old, schema='stage-v2-four-transport-five-v1', task_relative_repo=rel(TASK),
                created_utc=utc(), formal_target=len(slots), slots=slots, named_retries=retries,
                source_smoke_plan=rel(SMOKE / 'PLAN.json'), source_bindings=bindings,
                seed_provenance=f'random.Random({BATCH_SEED}).sample(range(1,2**31),10); physics/native pairs',
                seed_blocks=blocks, schedule='Williams square for blocks 1–4; fifth fixed A0/D0/D500/B',
                retry_policy='At most one named same-slot successor for an exact pre-Hub controlled-sidecar startup fault, after live owner, group and socket closure is proven. Preserve both attempts.',
                result_policy='Keep T95 reached, full-window miss, task early stop and engineering outcomes distinct. Continue only after closure; leave suspect evidence intact.',
                method_sources=dict(old['method_sources'], batch_driver=rel(Path(__file__)),
                                    inherited_postprocessor=rel(SMOKE / 'smoke.py')),
                resources=dict(old['resources'], minimum_free_disk_bytes_per_start=14*1024**3))
    post_case.save(PLAN, plan)
    PLAN.chmod(0o444)
    print(json.dumps(dict(plan=rel(PLAN), sha256=digest(PLAN), slots=len(slots), processes_started=0)))


def preflight(plan, slot):
    ready_path = REPO / slot['prepared_relative_repo']
    verify_hashes({rel(ready_path): slot['prepared_sha256']})
    ready = post_case.read(ready_path)
    block = plan['seed_blocks'][slot['block'] - 1]
    scene = REPO / slot['scene_relative_repo']
    template = post_case.read(REPO / slot['smoke_template_relative_repo'])
    if (ready['sim_budget'] != 120 or ready['scene_sha256'] != block['scene_sha256']
            or ready['scene_sha256'] != digest(scene)
            or ready['fixed_seeds'] != {key: block[key] for key in ready['fixed_seeds']}
            or any(ready[key] != template[key] for key in (
                'map', 'common_start_xy_yaw', 'world_sha256', 'reference', 'selection_condition',
                'navigation_condition', 'actual_parameters'))
            or ready['coordination_variant']['hq_bootstrap'] != smoke.HQ
            or ready['coordination_variant']['localization_launcher'] != smoke.SLAM):
        raise RuntimeError(f'Frozen stage-v2 treatment or seed differs for {slot["id"]}.')
    if any((REPO / slot[key]).exists() for key in ('ready_relative_repo', 'row_result_relative_repo')):
        raise RuntimeError(f'Attempt already has output: {slot["id"]}.')
    transport_preflight(plan, slot, ready)
    return ready


def verify_closure(slot, host_pid):
    case = REPO / slot['case_relative_repo']
    host = post_case.read(case.with_suffix('.host-exit.json'))
    cleanup = host['cli_daemon_cleanup']
    if (cleanup['case'] != str(case) or cleanup['session_id'] != slot['session_id']
            or not cleanup['cleanup_pass'] or not cleanup['all_recorded_pids_gone']):
        raise RuntimeError('Host ownership cleanup is unproven.')
    control = case.with_suffix('.time-control')
    controlled = post_case.read(control / 'process-exit.json')
    if controlled != host['controlled_time']:
        raise RuntimeError('Controlled exit evidence differs from the host record.')
    owners = post_case.lines(control / 'owned.jsonl')
    groups = {row['pgid'] for row in owners if 'pgid' in row}
    pids = {host_pid, *cleanup['original_recorded_pids'], *groups}
    pids.update(post_case.read(path)['child-pid'] for path in control.glob('*.bwrap-info.json')
                if path.stat().st_size)
    pids.update(row['pid'] for row in cleanup['matches'])
    if any((Path('/proc') / str(pid)).exists() for pid in pids):
        raise RuntimeError('Recorded attempt PID still exists.')
    for group in groups:
        try:
            os.killpg(group, 0)
        except ProcessLookupError:
            continue
        raise RuntimeError(f'Owned process group still exists: {group}')
    sockets = {str(p) for p in (control / 'ack.sock', REPO / slot['socket_relative_repo'])}
    sockets.update('/mnt/' + rel(Path(p)) for p in tuple(sockets))
    if any(line.split()[-1] in sockets for line in Path('/proc/net/unix').read_text().splitlines()):
        raise RuntimeError('An attempt socket still has a live owner.')
    return host, dict(pids=sorted(pids), process_groups=sorted(groups), sockets=sorted(sockets),
                      host_exit=rel(case.with_suffix('.host-exit.json')),
                      time_control_exit=rel(control / 'process-exit.json'))


def pre_hub_fault(slot, host, status):
    case = REPO / slot['case_relative_repo']
    controlled = host['controlled_time']
    roles = ('coordinator', 'clock_R', 'clock_C')
    recognized = {f"TimeoutError('Controlled sidecar startup exceeded existing IPC startup bound: {role}')"
                  for role in roles} | {f"RuntimeError('Controlled sidecar failed before Hub: {role}')"
                                        for role in roles}
    if (status and host.get('error') in recognized and host['runner_exit'] is None and 'hub_exit' not in host
            and host['controller_exit']['started'] is False and controlled['coordinator_final'] is None
            and not any(controlled['saved_clocks'].values()) and not any(
                path.exists() or path.is_symlink() for path in (case, REPO / slot['network_relative_repo'],
                    Path(slot['native_evidence_ram']), case.with_suffix('.native-load.json'),
                    case.with_suffix('.owned-runner.json'), case.with_suffix('.admission-used.json')))):
        return host['error']
    return None


def preserve_safe_exit(slot, proof_path):
    """Allow the next independent slot only with physical stop and closed requests."""
    if proof_path.exists():
        run_batch.verify_post_exit(post_case.read(proof_path), slot)
        return
    case = REPO / slot['case_relative_repo']
    raw = post_case.read(case / 'result.json')
    requests = raw['final_request_ownership']
    if not (raw['observed_stop'] is True and raw['lifecycle_pause_healthy'] is True
            and requests['authority_stopped'] is True and requests['closed'] is True
            and requests['unresolved_requests'] == [] and requests['record_errors'] == []
            and all(not value for value in requests['unterminated_UUIDs'].values())):
        raise RuntimeError('Physical stop or request closure is unproven.')


def execute(plan, slot):
    ready = preflight(plan, slot)
    identity = slot['id']
    ready.update(status='RELEASED_STAGE_V2_TRANSPORT', **dict.fromkeys(smoke.AUTHORIZATION, True),
                 dispatch_after_overall_batch_START=True,
                 root_review=dict(scope='Authorized serial formal extension', issued_utc=utc()))
    ready_path = REPO / slot['ready_relative_repo']
    post_case.save(ready_path, ready)
    journal(identity, 'CLAIMED', ready=rel(ready_path), ready_sha256=digest(ready_path),
            logical_slot=slot['logical_slot'], arm=slot['experiment_condition'])
    argv = [sys.executable, '-B', 'net01e/followup01/production_host.py', '--ready', str(ready_path)]
    environment = dict(os.environ, STAGE_V2_TRANSPORT_ARM=identity,
                       PATH=f"{TASK / 'shim'}:{os.environ['PATH']}")
    log = TASK / 'driver-logs' / f'{identity}.host.log'
    with log.open('xb') as stream:
        with subprocess.Popen(argv, cwd=REPO, env=environment, stdin=subprocess.DEVNULL,
                              stdout=stream, stderr=subprocess.STDOUT) as child:
            journal(identity, 'HOST_STARTED', pid=child.pid, argv=argv, log=rel(log))
            status = child.wait()
    journal(identity, 'HOST_EXITED', returncode=status)
    host, closure = verify_closure(slot, child.pid)
    fault = pre_hub_fault(slot, host, status)
    if fault:
        journal(identity, 'PRE_AUTONOMY_INFRASTRUCTURE_FAULT', error=fault, owner_closure=closure)
        return dict(state='PRE_AUTONOMY_INFRASTRUCTURE_FAULT', t95_sim_s=None)

    # The inherited function writes the actual q418 and stage-v2 witness artifacts.
    # Its smoke-only qualification exception leaves q418's classification on disk.
    smoke.TASK, smoke.JOURNAL = TASK, JOURNAL
    proof_path = REPO / slot['post_exit_proof_relative_repo']
    result_path = REPO / slot['classified_result_relative_repo']
    error = None
    try:
        smoke.postprocess(plan, slot, ready, status)
    except Exception as exc:
        error = repr(exc)
        preserve_safe_exit(slot, proof_path)
    result = post_case.read(result_path) if result_path.is_file() else {}
    proof = post_case.read(proof_path) if proof_path.is_file() else {}
    classification = result.get('batch_classification')
    if error is None:
        state = 'FULL_WINDOW_REACHED' if result['T95_sim_s'] is not None else 'FULL_WINDOW_MISSED'
    elif classification == 'TASK_INFORMATION_FRESHNESS_PROTECTION':
        state = 'TASK_EARLY_STOP'
    elif classification == 'WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE':
        state = 'VALID_WINDOW_POSTSTOP_EXIT_FAILURE'
    else:
        state = 'ENGINEERING_OR_EVIDENCE_FAILURE'
    actual = proof.get('actual_window')
    if actual is None and not proof:
        raw = post_case.read(REPO / slot['case_relative_repo'] / 'result.json')
        start = raw['autonomy_start_sim']
        elapsed = raw['sim_elapsed']
        if start is not None and elapsed is not None:
            actual = dict(start=start, end=start + elapsed, duration=elapsed)
    outcome = dict(state=state, t95_sim_s=result.get('T95_sim_s'), actual_window=actual,
                   raw_early_stop=bool(actual and actual['duration'] < 120),
                   q418_classification=classification, analysis_error=error,
                   result=rel(result_path) if result else None, owner_closure=closure)
    # A task early stop and a certified post-stop OS failure can still have a fully
    # retained RAM copy. The inherited path already releases RAM for strict windows.
    if error and proof and classification in run_batch.CONTINUE:
        run_batch.verify_post_exit(proof, slot)
        ram = Path(slot['native_evidence_ram'])
        if ram != Path('/dev/shm') / f'{TASK.name}-{identity}' or ram.is_symlink():
            raise RuntimeError('Invalid attempt-owned evidence path.')
        if ram.exists():
            shutil.rmtree(ram)
        post_case.save(proof_path.parent / 'RAM-release.json',
                       dict(released=True, source=str(ram), disk_raw_retained=True,
                            proof=rel(proof_path), utc=utc()))
    journal(identity, state, **{k: v for k, v in outcome.items() if k != 'state'})
    return outcome


def publish(plan, plan_hash, attempted, batch_state):
    resolutions = {item['logical_slot']: item for item in attempted}
    effective = [{**resolutions[slot['logical_slot']]['slot'],
                  'resolution': resolutions[slot['logical_slot']]['outcome']}
                 if slot['logical_slot'] in resolutions else dict(slot, resolution={'state': 'PENDING'})
                 for slot in plan['slots']]
    snapshot = dict(plan, original_plan_relative_repo=rel(PLAN), original_plan_sha256=plan_hash,
                    updated_utc=utc(), batch_state=batch_state, slots=effective, attempts=attempted)
    temp = TASK / '.RESULTS_PLAN.tmp'
    with temp.open('w') as stream:
        json.dump(snapshot, stream, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(RESULTS)


def run(plan):
    if JOURNAL.exists() or RESULTS.exists():
        raise RuntimeError('This batch already has a dispatch history.')
    plan_hash = digest(PLAN)
    verify_hashes(plan['source_bindings'])
    attempts = []
    publish(plan, plan_hash, attempts, 'RUNNING')
    journal('BATCH', 'START', pid=os.getpid(), plan=rel(PLAN), plan_sha256=plan_hash)
    try:
        for slot, retry in zip(plan['slots'], plan['named_retries'], strict=True):
            for current in (slot, retry):
                if digest(PLAN) != plan_hash:
                    raise RuntimeError('Preregistered plan changed.')
                verify_hashes(plan['source_bindings'])
                outcome = execute(plan, current)
                attempts.append(dict(logical_slot=slot['logical_slot'], slot=current, outcome=outcome))
                publish(plan, plan_hash, attempts, 'RUNNING')
                if outcome['state'] != 'PRE_AUTONOMY_INFRASTRUCTURE_FAULT' or current is retry:
                    break
                journal(retry['id'], 'NAMED_RETRY_AUTHORIZED', predecessor=slot['id'],
                        reason='Exact pre-Hub sidecar startup fault and verified owner closure')
    except Exception as exc:
        journal('BATCH', 'BLOCKED', attempt=current['id'], error=repr(exc))
        publish(plan, plan_hash, attempts, 'BLOCKED')
        raise
    publish(plan, plan_hash, attempts, 'COMPLETE')
    journal('BATCH', 'COMPLETE', logical_slots=len(plan['slots']), physical_attempts=len(attempts),
            results=rel(RESULTS))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'preflight', 'run'))
    action = parser.parse_args().action
    with (TASK / 'execution.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if action == 'prepare':
            prepare()
            return
        plan = post_case.read(PLAN)
        if action == 'preflight':
            verify_hashes(plan['source_bindings'])
            ready_by_arm = set()
            for slot in plan['slots'] + plan['named_retries']:
                if slot['experiment_condition'] not in ready_by_arm:
                    preflight(plan, slot)
                    ready_by_arm.add(slot['experiment_condition'])
                else:
                    post_case.preflight(plan, slot, post_case.read(REPO / slot['prepared_relative_repo']))
            print(json.dumps(dict(preflight_pass=True, slots=len(plan['slots']),
                                  named_retries=len(plan['named_retries']), processes_started=0)))
            return
        run(plan)


if __name__ == '__main__':
    main()
