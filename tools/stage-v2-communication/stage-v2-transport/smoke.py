#!/usr/bin/env python3
"""Prepare, preflight or explicitly release one stage-v2 transport smoke arm."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
V2 = TASK.parent / 'base26-v2'
FIXTURE = V2 / 'ready/h02.json'
PLAN = TASK / 'PLAN.json'
JOURNAL = TASK / 'execution.jsonl'
ARMS = {'A0': 'q01', 'D0': 'q03', 'D500': 'q07', 'B': 'q05'}
AUTHORIZATION = ('execution_authorized', 'authorized_gz01_execution', 'authorized_net01_execution')
HQ = 'net01/navigation_stage/four_transport_plain_bootstrap.py'
SLAM = 'net01/navigation_stage/four_transport_slam_launch.py'

sys.path[:0] = [str(TASK.parent / name) for name in ('rp22', 'base26-v2', 'base26', 'rc24')]
from four_arm import Q418, digest, post_case, preflight as transport_preflight, run_batch, utc


def rel(path):
    return str(path.relative_to(REPO))


def prepare():
    if PLAN.exists():
        raise FileExistsError(PLAN)
    fixture = post_case.read(FIXTURE)
    held = post_case.read(V2 / 'HOLDOUT.json')
    template_plan = post_case.read(Q418 / 'PLAN.json')
    stage_dir = REPO / 'net01/navigation_stage'
    binding = fixture['coordination_variant']
    sources = {name: expected for name, expected in binding['source_sha256'].items()
               if name.startswith('net01/')}
    for path in (REPO / HQ, REPO / SLAM, stage_dir / 'four_transport_contract.py',
                 *(TASK / 'shim' / name for name in ('bwrap', 'python3', 'ros2', 'scope.py'))):
        sources[rel(path)] = digest(path)
    binding.update(hq_bootstrap=HQ, localization_launcher=SLAM, source_sha256=sources,
                   bound_utc=utc(), original_policy_binding=rel(V2 / 'COORDINATION_BINDING.json'))
    for directory in ('scenes', 'prepared', 'ready', 'i', 'driver-logs', 'post-exit'):
        (TASK / directory).mkdir(exist_ok=True)
    scene_source = REPO / fixture['scene_relative_phase']
    scene = TASK / 'scenes/h02.json'
    if digest(scene_source) != fixture['scene_sha256']:
        raise RuntimeError('Held h02 scene changed.')
    shutil.copyfile(scene_source, scene) if not scene.exists() else None
    if digest(scene) != fixture['scene_sha256']:
        raise RuntimeError('Task-owned scene does not match held h02.')
    seeds = fixture['fixed_seeds']
    slots = []
    for ordinal, (arm, template) in enumerate(ARMS.items(), 1):
        identity = arm.lower()
        prefix = rel(TASK / identity)
        post = TASK / 'post-exit' / identity
        socket = rel(TASK / 'i' / f'{identity}.sock')
        session = 2026120700 + 60 + ordinal
        ram = f'/dev/shm/stage-v2-transport-{identity}'
        template_path = Q418 / 'ready' / f'{template}.json'
        transport = post_case.read(template_path)
        ready = post_case.read(FIXTURE)
        network = transport['network']
        physical = network['comparison_condition']
        delay = network.get('ros_delay')
        network.update(label=f'stage-v2-transport-h02-{arm}', session_id=session,
                       native_rng_seed=seeds['network_seed'], native_rng_run=seeds['native_rng_run'],
                       socket_relative_repo=socket, socket_container=f'/mnt/{socket}',
                       hub_output_relative_repo=prefix + '.network', native_evidence_ram=ram)
        ready.update(network=network, coordination_variant=binding,
                     status='PREPARED_NOT_RELEASED', **dict.fromkeys(AUTHORIZATION, False),
                     root_review=None, dispatch_after_overall_batch_START=False,
                     protocol_relative_phase=rel(PLAN), case_relative_phase=prefix, scene_relative_phase=rel(scene),
                     purpose='Stage-v2 four-transport smoke on the held Rooms6101-Wide-v1 h02 fixture',
                     physical_case_id=identity, logical_slot=identity, trial_slot=ordinal, comparison_slot=ordinal,
                     experiment_condition=arm, communication_arm=arm, physical_path=physical,
                     comparison_group=TASK.name, cohort=TASK.name, ready_generated_utc=utc(),
                     startup_delivery_path=transport['startup_delivery_path'],
                     actual_parameters=dict(transport['actual_parameters'], experiment_condition=arm,
                                            do_loop_closing=False),
                     formal_checkpoint={'scope': 'Explicit main dispatch of one arm at a time'})
        ready['evaluation']['output_relative_repo'] = rel(post / 'T95')
        ready['offline_method_sha256_relative_repo'][rel(Path(__file__).resolve())] = digest(Path(__file__))
        prepared = TASK / 'prepared' / f'{identity}.json'
        post_case.save(prepared, ready)
        slots.append(dict(id=identity, slot=ordinal, logical_slot=identity, physical_case_id=identity,
                          map=fixture['map'], block=1, condition=arm, experiment_condition=arm,
                          navigation_condition='coordination', selection_condition='plain',
                          physical_path=physical, expected_ros_delay=delay, hold_applicable=physical == 'A1',
                          nominal_added_one_way_delay_wall_ms=None if delay is None else delay['one_way_wall_ms'],
                          physics_seed=seeds['physics_seed'], native_rng_seed=seeds['network_seed'],
                          native_rng_run=seeds['native_rng_run'], session_id=session, native_evidence_ram=ram,
                          source_ready_relative_repo=rel(FIXTURE), transport_template_relative_repo=rel(template_path),
                          scene_source_relative_repo=rel(scene_source), scene_relative_repo=rel(scene),
                          case_relative_repo=prefix, network_relative_repo=prefix + '.network',
                          socket_relative_repo=socket, socket_container=f'/mnt/{socket}',
                          prepared_relative_repo=rel(prepared), prepared_sha256=digest(prepared),
                          ready_relative_repo=rel(TASK / 'ready' / f'{identity}.json'),
                          post_exit_proof_relative_repo=rel(post / 'proof.json'),
                          classified_result_relative_repo=rel(post / 'result.json'),
                          row_result_relative_repo=rel(post / 'row.json'),
                          coverage_series_relative_repo=rel(post / 'T95/central_merged.csv'),
                          transport_evidence_relative_repo=rel(post / 'delivery.json'),
                          navigation_transport_relative_repo=rel(post / 'navigation-transport.json'),
                          runtime_witness_relative_repo=rel(post / 'runtime-witness.json'),
                          trajectory_relative_repo=prefix + '/trajectories.csv'))
    methods = dict(template_plan['method_sources'], batch_driver=rel(Path(__file__).resolve()))
    del methods['summary']
    post_case.save(PLAN, dict(schema='stage-v2-four-transport-smoke-v1', created_utc=utc(),
                             task_relative_repo=rel(TASK), formal_target=len(slots),
                             fixtures={fixture['map']: held['fixtures'][fixture['map']]},
                             fixed_selector_checkpoint=held['fixed_selector_checkpoint'],
                             held_ready_sha256=digest(FIXTURE), held_fixture='h02',
                             budget=template_plan['budget'], resources=template_plan['resources'],
                             conditions={arm: template_plan['conditions']['A1' if arm == 'D0' else arm] for arm in ARMS},
                             common_policy=dict(template_plan['common_policy'], navigation_baseline_ready=rel(FIXTURE),
                                                selector=binding['plain_revision'], slam=binding['localization_revision']),
                             method_sources=methods, slots=slots))
    print(json.dumps(dict(plan=rel(PLAN), slots=list(ARMS), processes_started=0)), flush=True)


def preflight(plan, slot):
    prepared = REPO / slot['prepared_relative_repo']
    if digest(prepared) != slot['prepared_sha256'] or digest(FIXTURE) != plan['held_ready_sha256']:
        raise RuntimeError('Prepared READY or held h02 READY changed.')
    ready = post_case.read(prepared)
    fixture = post_case.read(FIXTURE)
    if (ready['sim_budget'] != 120 or ready['fixed_seeds'] != fixture['fixed_seeds']
            or ready['scene_sha256'] != fixture['scene_sha256']
            or any(ready[key] != fixture[key] for key in ('map', 'common_start_xy_yaw', 'world_sha256', 'reference'))):
        raise RuntimeError('Stage-v2 fixture or 120 simulation second scope changed.')
    for name, expected in ready['coordination_variant']['source_sha256'].items():
        if digest(REPO / name) != expected:
            raise RuntimeError(f'Bound stage-v2 source changed: {name}')
    for path in (REPO / slot['ready_relative_repo'], (REPO / slot['row_result_relative_repo']).parent,
                 TASK / 'driver-logs' / f"{slot['id']}.host.log"):
        if path.exists() or path.is_symlink():
            raise FileExistsError(path)
    transport_preflight(plan, slot, ready)
    return ready


def postprocess(plan, slot, ready, status):
    output = (REPO / slot['row_result_relative_repo']).parent
    output.mkdir(exist_ok=False)
    proof = post_case.verify(plan, slot, ready, output / 'proof.json')
    run_batch.verify_post_exit(proof, slot)
    run_batch.append(JOURNAL, slot['id'], 'POST_EXIT_COPY_PROVEN', proof=slot['post_exit_proof_relative_repo'])
    run_batch.append(JOURNAL, slot['id'], 'ANALYSIS_CLAIMED')
    result = post_case.analyze(plan, slot, ready, output)
    outcome = result['batch_classification']
    # Keep q418's transport observations separate from task-window qualification.
    # The actual shared phase can remain unexercised if first goals do not complete.
    if (status == 0 and outcome in ('QUALIFIED_REACHED_CONTINUE', 'QUALIFIED_UNREACHED_CONTINUE')
            and result['task_window_measurement_qualified'] is True and result['clean_exit'] is True
            and all(result['engineering_checks'].values()) and proof['actual_attempt_count'] == 23
            and proof['actual_window'] == dict(start=20.0, end=140.0, duration=120.0)):
        from acceptance_evidence import actual_geometry
        from stage_evidence import slam_application
        from summarize_coordination import application_and_policy

        case = REPO / slot['case_relative_repo']
        policy = application_and_policy(slot, ready, proof)
        slam = slam_application(slot, ready)
        geometry = actual_geometry(slot, ready, case, proof)
        post_case.save(output / 'coordination-selector-witness.json', policy)
        post_case.save(output / 'runtime-witness.json', dict(
            arm=slot['experiment_condition'], actual_geometry=geometry, allocation_events=policy['applications'],
            actual_policy_events=policy['actual_policy_events'], actual_nn_forward_outputs=policy['actual_nn_forward_outputs'],
            encoded_dimension=policy['encoded_dimension'], continuous_local_slam=slam,
            navigation_transport=post_case.read(output / 'navigation-transport.json')))
    else:
        raise RuntimeError(f"{slot['id']} did not qualify for the full 120-second smoke window: {outcome}")

    ram = Path(slot['native_evidence_ram'])
    if ram != Path('/dev/shm') / f"{TASK.name}-{slot['id']}" or ram.is_symlink():
        raise RuntimeError('Invalid task-owned RAM path.')
    if ram.exists():
        shutil.rmtree(ram)
    post_case.save(output / 'RAM-release.json', dict(released=True, source=str(ram), disk_raw_retained=True,
                                                   proof=slot['post_exit_proof_relative_repo'], utc=utc()))
    run_batch.append(JOURNAL, slot['id'], outcome, result=slot['classified_result_relative_repo'])
    print(json.dumps(dict(arm=slot['experiment_condition'], state=outcome, t95_sim_s=result['T95_sim_s'])), flush=True)


def run(plan, slot):
    identity = slot['id']
    ready = preflight(plan, slot)
    ready.update(status='RELEASED_STAGE_V2_TRANSPORT', **dict.fromkeys(AUTHORIZATION, True),
                 dispatch_after_overall_batch_START=True,
                 root_review=dict(scope='Main-coordinated explicit single-arm smoke dispatch', issued_utc=utc()))
    ready_path = REPO / slot['ready_relative_repo']
    post_case.save(ready_path, ready)
    run_batch.append(JOURNAL, identity, 'CLAIMED', ready=rel(ready_path))
    argv = [sys.executable, '-B', 'net01e/followup01/production_host.py', '--ready', str(ready_path)]
    run_batch.append(JOURNAL, identity, 'HOST_DISPATCH', argv=argv)
    environment = dict(os.environ, STAGE_V2_TRANSPORT_ARM=identity, PATH=f"{TASK / 'shim'}:{os.environ['PATH']}")
    with (TASK / 'driver-logs' / f'{identity}.host.log').open('xb') as stream:
        with subprocess.Popen(argv, cwd=REPO, env=environment, stdin=subprocess.DEVNULL,
                              stdout=stream, stderr=subprocess.STDOUT) as child:
            run_batch.append(JOURNAL, identity, 'HOST_STARTED', pid=child.pid)
            status = child.wait()
    run_batch.append(JOURNAL, identity, 'HOST_EXITED', returncode=status)
    try:
        postprocess(plan, slot, ready, status)
    except Exception as error:
        run_batch.append(JOURNAL, identity, 'ENGINEERING_BLOCK_STOP_ROOT_REVIEW', error=repr(error))
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action', required=True)
    actions.add_parser('prepare')
    actions.add_parser('preflight').add_argument('arm', nargs='?', choices=ARMS)
    actions.add_parser('run').add_argument('arm', choices=ARMS)
    args = parser.parse_args()
    if args.action == 'prepare':
        return prepare()
    plan = post_case.read(PLAN)
    slots = {slot['experiment_condition']: slot for slot in plan['slots']}
    if args.action == 'preflight':
        selected = [args.arm] if args.arm else list(slots)
        for arm in selected:
            preflight(plan, slots[arm])
        print(json.dumps(dict(preflight_pass=True, arms=selected, processes_started=0)), flush=True)
        return
    with (TASK / 'execution.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous = run_batch.prior_states(JOURNAL)
        if slots[args.arm]['id'] in previous:
            raise RuntimeError('This arm already has an attempt. Its files are retained.')
        run(plan, slots[args.arm])


if __name__ == '__main__':
    main()
