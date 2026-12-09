#!/usr/bin/env python3
"""Run the fixed PPO selector on the exact stage-v2 transport-five schedule."""

import importlib.util
from pathlib import Path

TASK = Path(__file__).resolve().parent
FIVE = TASK.parent / 'stage-v2-transport-five'
REPO = TASK.parents[1]
PLAN = TASK / 'PLAN.json'
HQ = 'net01/navigation_stage/four_transport_ppo_bootstrap.py'
SELECTOR = 'frozen-ppo-v1.1.0'
SESSION_BASE = 2026121600

spec = importlib.util.spec_from_file_location('stage_v2_transport_five', FIVE / 'batch.py')
serial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(serial)
from stage_ppo_postprocess import postprocess

post_case, digest, rel = serial.post_case, serial.digest, serial.rel


def owned_path(value):
    return value.replace(rel(FIVE) + '/', rel(TASK) + '/', 1)


def prepare_attempt(original, methods, runtime):
    source = REPO / original['prepared_relative_repo']
    serial.verify_hashes({rel(source): original['prepared_sha256']})
    ready = post_case.read(source)
    network = ready['network']
    slot = {key: owned_path(value) if key.endswith('_relative_repo') and isinstance(value, str)
            and key != 'scene_relative_repo' else value for key, value in original.items()}
    identity = slot['id']
    session = SESSION_BASE + slot['slot'] + (20 if 'setup_predecessor' in original else 0)
    prefix = slot['case_relative_repo']
    slot.update(selection_condition='ppo', session_id=session, plain_case=original['id'],
                plain_prepared_relative_repo=rel(source), plain_prepared_sha256=original['prepared_sha256'],
                socket_container='/mnt/' + slot['socket_relative_repo'],
                native_evidence_ram=f'/dev/shm/{TASK.name}-{identity}')
    network.update(label=f'{TASK.name}-{identity}-{slot["experiment_condition"]}', session_id=session,
                   socket_relative_repo=slot['socket_relative_repo'], socket_container=slot['socket_container'],
                   hub_output_relative_repo=slot['network_relative_repo'], native_evidence_ram=slot['native_evidence_ram'])
    ready.update(selection_condition='ppo', case_relative_phase=prefix, protocol_relative_phase=rel(PLAN),
                 comparison_group=TASK.name, cohort=TASK.name, ready_generated_utc=serial.utc(),
                 purpose='Fixed PPO v1.1.0 matched to the stage-v2 transport-five 120-second schedule')
    binding = ready['coordination_variant']
    binding.update(hq_bootstrap=HQ, ppo_marker='base26_frozen_ppo_applied', ppo_revision=SELECTOR)
    binding['source_sha256'].update(runtime)
    ready['evaluation']['output_relative_repo'] = owned_path(ready['evaluation']['output_relative_repo'])
    ready['offline_method_sha256_relative_repo'].update(methods)
    prepared = REPO / slot['prepared_relative_repo']
    post_case.save(prepared, ready)
    return dict(slot, prepared_sha256=digest(prepared))


def prepare():
    if PLAN.exists():
        raise FileExistsError(PLAN)
    old = post_case.read(FIVE / 'PLAN.json')
    serial.verify_hashes(old['source_bindings'])
    for name in ('prepared', 'ready', 'i', 'driver-logs', 'post-exit'):
        (TASK / name).mkdir(exist_ok=True)
    code = (Path(__file__).resolve(), TASK / 'stage_ppo_postprocess.py', TASK / 'ppo_runtime_evidence.py',
            TASK.parent / 'base26-ppo/ppo_evidence.py')
    methods = {rel(path): digest(path) for path in code}
    runtime = {name: digest(REPO / name) for name in
               (HQ, *(rel(TASK / 'shim' / name) for name in serial.SHIM_NAMES))}
    scenes = {block['scene_relative_repo']: block['scene_sha256'] for block in old['seed_blocks']}
    serial.verify_hashes(scenes)
    bindings = {**old['source_bindings'], **scenes, **methods, **runtime, rel(FIVE / 'PLAN.json'): digest(FIVE / 'PLAN.json')}
    sessions = range(SESSION_BASE + 1, SESSION_BASE + 41)
    for path in TASK.parent.glob('*/ready/*.json'):
        if post_case.read(path).get('network', {}).get('session_id') in sessions:
            raise RuntimeError(f'New session collides with existing READY {path}')
    slots = [prepare_attempt(slot, methods, runtime) for slot in old['slots']]
    retries = [prepare_attempt(slot, methods, runtime) for slot in old['named_retries']]
    plan = dict(old, schema='stage-v2-four-transport-ppo-v1', task_relative_repo=rel(TASK),
                created_utc=serial.utc(), matched_simple_plan=rel(FIVE / 'PLAN.json'),
                matched_simple_results=rel(FIVE / 'RESULTS_PLAN.json'),
                source_bindings=bindings, slots=slots, named_retries=retries,
                common_policy=dict(old['common_policy'], selector=SELECTOR),
                method_sources=dict(old['method_sources'], batch_driver=rel(Path(__file__)),
                                    serial_driver=rel(FIVE / 'batch.py'), ppo_postprocessor=rel(code[1]),
                                    ppo_inference_witness=rel(code[2])))
    post_case.save(PLAN, plan)
    PLAN.chmod(0o444)
    print(f'{rel(PLAN)} prepared with {len(slots)} slots and {len(retries)} named pre-Hub retries')


def preflight(plan, slot):
    prepared = REPO / slot['prepared_relative_repo']
    source = REPO / slot['plain_prepared_relative_repo']
    serial.verify_hashes({rel(prepared): slot['prepared_sha256'], rel(source): slot['plain_prepared_sha256']})
    ready, original = post_case.read(prepared), post_case.read(source)
    block = plan['seed_blocks'][slot['block'] - 1]
    binding, original_binding = ready['coordination_variant'], original['coordination_variant']
    if (ready['sim_budget'] != 120 or ready['scene_relative_phase'] != block['scene_relative_repo']
            or ready['scene_sha256'] != block['scene_sha256']
            or ready['fixed_seeds'] != {key: block[key] for key in original['fixed_seeds']}
            or ready['checkpoint_sha256'] != plan['fixed_selector_checkpoint']
            or (ready['arm'], ready['selection_condition']) != ('rl', 'ppo')
            or binding['hq_bootstrap'] != HQ or binding['ppo_revision'] != SELECTOR
            or binding['localization_launcher'] != serial.smoke.SLAM
            or binding['localization_revision'] != original_binding['localization_revision']
            or binding['coordination_revision'] != original_binding['coordination_revision']):
        raise RuntimeError(f'Frozen fixture, PPO, SLAM or seed binding differs for {slot["id"]}.')
    serial.verify_hashes(binding['source_sha256'])
    serial.transport_preflight(plan, slot, ready)
    return ready


def main():
    serial.TASK = TASK
    serial.PLAN = PLAN
    serial.RESULTS = TASK / 'RESULTS_PLAN.json'
    serial.JOURNAL = TASK / 'execution.jsonl'
    serial.prepare = prepare
    serial.preflight = preflight
    serial.smoke.postprocess = postprocess
    serial.main()


if __name__ == '__main__':
    main()
