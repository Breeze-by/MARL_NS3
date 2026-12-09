"""Qualify the original transport window with PPO-specific execution evidence."""

from pathlib import Path
import shutil
import sys

import smoke
from smoke import post_case, run_batch
from summarize_coordination import application_and_policy

TASK = Path(__file__).resolve().parent
REPO = TASK.parents[1]
sys.path.insert(0, str(TASK.parent / 'base26-ppo'))
from ppo_evidence import actual_geometry, slam_application


def apply_runtime_witness(slot, ready, proof, output):
    from ppo_runtime_evidence import actual_ppo

    case = REPO / slot['case_relative_repo']
    scope = post_case.read(case / 'base26-hq-bootstrap.json')
    bootstrap = ready['coordination_variant']['hq_bootstrap']
    if (scope['case'] != '/mnt/' + slot['case_relative_repo']
            or scope['hq_bootstrap'] != bootstrap or scope['argv'][:2] != ['-B', '/mnt/' + bootstrap]
            or scope['arm'] != slot['experiment_condition']):
        raise RuntimeError('Actual owned HQ launch did not select the bound four-transport PPO entry.')
    geometry = actual_geometry(slot, ready, case, proof)
    actual_starts = geometry['spawn_command_xy_yaw']
    if [actual_starts[name] for name in ('tb1', 'tb2', 'tb3')] != ready['common_start_xy_yaw']:
        raise RuntimeError('Actual PPO launch starts differ from the matched simple READY.')
    slam = slam_application(slot, ready)
    policy = application_and_policy(slot, ready, proof)
    ppo = actual_ppo(case, ready, proof)
    if ppo['actual_cpu_forward_calls'] != policy['actual_policy_events']:
        raise RuntimeError('Owned PPO forward count differs from the observed task decisions.')
    post_case.save(output / 'coordination-selector-witness.json', policy)
    post_case.save(output / 'runtime-witness.json', dict(
        arm=slot['experiment_condition'], matched_simple_case=slot['plain_case'],
        actual_geometry=geometry, allocation_events=policy['applications'],
        actual_policy_events=policy['actual_policy_events'],
        actual_nn_forward_outputs=ppo['actual_cpu_forward_calls'],
        encoded_dimension=policy['encoded_dimension'], frozen_ppo=ppo, hq_bootstrap=scope,
        continuous_local_slam=slam, navigation_transport=post_case.read(output / 'navigation-transport.json')))


def postprocess(plan, slot, ready, status):
    output = (REPO / slot['row_result_relative_repo']).parent
    output.mkdir(exist_ok=False)
    proof = post_case.verify(plan, slot, ready, output / 'proof.json')
    run_batch.verify_post_exit(proof, slot)
    run_batch.append(smoke.JOURNAL, slot['id'], 'POST_EXIT_COPY_PROVEN', proof=slot['post_exit_proof_relative_repo'])
    run_batch.append(smoke.JOURNAL, slot['id'], 'ANALYSIS_CLAIMED')
    result = post_case.analyze(plan, slot, ready, output)
    outcome = result['batch_classification']
    strict_window = (status == 0 and outcome in ('QUALIFIED_REACHED_CONTINUE', 'QUALIFIED_UNREACHED_CONTINUE')
                     and result['task_window_measurement_qualified'] is True and result['clean_exit'] is True
                     and all(result['engineering_checks'].values()))
    if (strict_window or outcome == 'WINDOW_VALID_POSTSTOP_EXIT_FAILURE_CONTINUE') and (
            proof['actual_attempt_count'] == 23
            and proof['actual_window'] == dict(start=20.0, end=140.0, duration=120.0)):
        apply_runtime_witness(slot, ready, proof, output)
    else:
        raise RuntimeError(f'{slot["id"]} did not qualify for a full observed PPO window: {outcome}')
    if not strict_window:
        raise RuntimeError(f'{slot["id"]} has a verified PPO window and a classified post-stop exit fault.')

    ram = Path(slot['native_evidence_ram'])
    if ram != Path('/dev/shm') / f"{TASK.name}-{slot['id']}" or ram.is_symlink():
        raise RuntimeError('Invalid PPO attempt-owned RAM path.')
    if ram.exists():
        shutil.rmtree(ram)
    post_case.save(output / 'RAM-release.json', dict(released=True, source=str(ram), disk_raw_retained=True,
                                                   proof=slot['post_exit_proof_relative_repo'], utc=smoke.utc()))
    run_batch.append(smoke.JOURNAL, slot['id'], outcome, result=slot['classified_result_relative_repo'])
