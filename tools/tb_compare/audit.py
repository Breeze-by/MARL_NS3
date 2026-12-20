"""Post-exit Waffle comparison. Keep the EXP-05 action and map audits intact."""
import argparse
from collections import defaultdict
from functools import partial
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.exp05 import maps_audit
from tools.exp05.maps_audit import read


def check_exit(case):
    task = ROOT/case.parent
    states = [e['state'] for e in map(json.loads, (task/'execution.jsonl').read_text().splitlines())
              if e['slot'] == case.name]
    if not states or states[-1] != 'QUALIFIED_WINDOW':
        raise ValueError(f'{case}: no qualified window for post-exit analysis')
    proof = read(task/'post-exit'/case.name/'proof.json')
    if (proof['case_relative_repo'] != str(case) or not all(proof[k] for k in (
            'all_owners_writers_gone', 'copy_complete', 'original_run_stop_network_qualification',
            'owned_requests_closed', 'original_safe_stop'))):
        raise ValueError(f'{case}: incomplete stop, ownership or copy evidence')
    return proof


def scene_inputs(scene, ready, *, transport_check=None):
    from tools.tb_compare.prepare import condition, slot_for, sources

    case = Path(ready['case_relative_phase'])
    task, name = case.parent, case.name
    slot = slot_for(task, name)
    arm = condition(name)
    config = dict(arm, map=scene['id'], scene_id=scene['id'])
    seeds = dict(physics_seed=slot['physics_seed'], network_seed=slot['network_seed'], native_rng_run=1)
    fixture = task/'fixtures'/arm['reference']
    original = read(fixture/'scene.json')
    qualified = read(fixture/'qualification.json')
    order = read(Path(ready['exp02']['workorder']))
    net = ready['network']
    if transport_check is not None:
        transport_check(task.resolve(), slot, ready)
    elif not net['direct_reference'] or net['ros_delay']['condition'] != 'A0':
        raise ValueError(f'{case}: expected ROS-direct A0')
    if (any(slot[k] != v for k,v in arm.items()) or ready['exp02']['phase'] != 'tb_compare'
            or ready['physical_case_id'] != name or order['physical_case_id'] != name
            or ready['exp05_maps'] != config or order['exp05_maps'] != config or ready['map'] != scene['id']
            or order['mode'] != 'exploration' or order['goals'] or order['resources'] or 'exp03_rooms' in ready
            or order['window_g'] != [20, 140] or ready['evaluation']['task_window_g'] != order['window_g']
            or ready['fixed_seeds'] != seeds or slot['session'] != net['session_id']
            or net['native_rng_seed'] != seeds['network_seed'] or net['native_rng_run'] != 1):
        raise ValueError(f'{case}: assignment, scene, transport or work order mismatch')

    bindings = ready['exp02']['source_bindings']
    needed = {str(task/'plan.json'), str(fixture/'scene.json'), str(fixture/'qualification.json'),
              ready['scene_relative_phase'], ready['exp02']['workorder'], scene['world_relative_phase'],
              *(str(p.relative_to(ROOT)) for p in sources(config))}
    if name.endswith('r'):
        needed.add(str(task/f'{name}.retry.json'))
    if not needed.issubset(bindings):
        raise ValueError(f'{case}: missing bindings {needed.difference(bindings)}')
    for path, signature in bindings.items():
        if sha256(Path(path).read_bytes()).hexdigest() != signature:
            raise ValueError(f'{case}: sealed input changed: {path}')
    decisions = 23
    if 'decision_period_s' in slot:
        from tools.tb_t98.cadence import schedule_ns
        decisions = len(schedule_ns(slot['decision_period_s']))
    starts = [[r['x'],r['y'],r['yaw']] for r in scene['robots']]
    if not (qualified['qualified'] and qualified['scene_relative_phase'] == str(fixture/'scene.json')
            and qualified['physics_seed'] == original['physics_seed']
            and scene == dict(original, physics_seed=seeds['physics_seed'], maximum_autonomy_sim_s=120,
                              maximum_decisions=decisions)
            and scene['world_relative_phase'] == qualified['world_relative_phase']
            and scene['world_sha256'] == ready['world_sha256'] == bindings[scene['world_relative_phase']]
            and starts == qualified['starts'] == ready['common_start_xy_yaw']
            and qualified['reference_cells'] == ready['reference']['cells'] == round(scene['reference_area_m2']/.0025)
            and qualified['reference_boundary_connections'] == scene['reference_boundary_connections']):
        raise ValueError(f'{case}: geometry, seed or reference mismatch')
    return argparse.Namespace(world=ROOT/scene['world_relative_phase'], assets=ROOT/'assets/gazebo_models',
                              positions=';'.join(f'{x},{y}' for x,y,_ in starts), budget_s=120., central_capture=None)


def check_runtime(case, ready, proof):
    result = read(case/'result.json')
    loaded = read(case/'loaded-driver.json')
    pid = result['gzserver_pid']
    launch, = [line.split() for line in (case/'processes.txt').read_text().splitlines()
               if ' gzserver ' in line and line.split()[0] == str(pid)]
    seeds = ready['fixed_seeds']
    native = proof['original_native_effective']
    driver = Path('/project/workspace/build/base01_diff_drive/libbase01_diff_drive.so')
    if ready.get('tb_t98', {}).get('motion_revision') == 'waffle-safe-v1':
        driver = case.parent/'motion'/driver.name
    spawned = set()
    for event in map(json.loads, (case/'startup-spawn-events.jsonl').read_text().splitlines()):
        if event['kind'] == 'original_spawn_entity_exit' and event['returncode'] == 0:
            args = event['actual_command']
            if args[args.index('-file')+1] == f'/mnt/{case}/effective_contact_robot.sdf':
                spawned.add(args[args.index('-entity')+1])
    if (f"--seed={seeds['physics_seed']}" not in launch
            or (native['rng_seed'], native['rng_run']) != (seeds['network_seed'], seeds['native_rng_run'])
            or spawned != {'tb1', 'tb2', 'tb3'}
            or loaded['pid'] != pid or loaded['sha256'] != sha256(driver.read_bytes()).hexdigest()
            or not any(int(line.split()[4]) == driver.stat().st_ino for line in loaded['maps'])
            or sha256((case/'effective_contact_robot.sdf').read_bytes()).hexdigest()
            != ready['expected_effective_robot_sha256']):
        raise ValueError(f'{case}: actual driver, body or seeds differ from the Waffle work order')
    return dict(gzserver_pid=pid, driver_sha256=loaded['sha256'], sdf_sha256=ready['expected_effective_robot_sha256'])


def receipts(case, ready):
    """Validate this comparison's F0/F1 entry and extract real EXP-05 action records."""
    from room_coordination import plain_selector, route_admission

    task, name = case.parent, case.name
    used = read(task/f'{name}.admission-used.json')
    boot = read(case/'exp02-hq-bootstrap.json')
    session = ready['network']['session_id']
    config = ready['exp05_maps']
    variant = config['assignment_variant']
    coord = ready['coordination_variant']
    if (sha256((task/'ready'/f'{name}.json').read_bytes()).hexdigest() != used['ready_sha256']
            or ready['case_relative_phase'] != str(case) or boot['session'] != session
            or boot['source_bindings'] != ready['exp02']['source_bindings']
            or coord['hq_bootstrap'] != 'tools/tb_compare/hq.py'
            or boot['argv'][:2] != ['-B', '/mnt/'+coord['hq_bootstrap']]):
        raise ValueError(f'{case}: consumed work order or HQ entry mismatch')
    kinds = {'exp05_selector_action', 'exp05_selector_applied', 'room_plain_selector_action',
             'room_plain_selector_applied', 'traditional_real_decision', 'rl_joint_action', 'goal_reserved',
             'gz01_allocation_wall', 'exp02_hq_workorder', 'room_counterflow_applied', 'exp04_candidates'}
    events = defaultdict(list)
    with (case/'controller/allocation-events.jsonl').open() as stream:
        for e in map(json.loads, stream):
            if e['kind'] in ('rl_real_inference', 'exp03_h11_installed', 'exp03_h11_intent'):
                raise ValueError(f"{case}: unexpected {e['kind']}")
            if e['kind'] in kinds:
                events[e['kind']].append(e)
    route, = events['room_counterflow_applied']
    order, = events['exp02_hq_workorder']
    if not (order['mode'] == 'exploration' and order['frontier_policy_and_c0_route_checks']
            and order['map'] == config['map'] and order['workorder'] == '/mnt/'+ready['exp02']['workorder']
            and route['revision'] == coord['coordination_revision'] == route_admission.REVISION
            and route['prefix_m'] == route_admission.PREFIX_M
            and route['separation_m'] == ready['actual_parameters']['initial_route_pair_centreline_separation_m']):
        raise ValueError(f'{case}: original C0 was not installed')

    active, other = 'room_plain_selector', 'exp05_selector'
    if variant != 'A0':
        active, other = other, active
    installed, = events[active+'_applied']
    events['reference'] = events[active+'_action']
    if (events[other+'_applied'] or events[other+'_action'] or route['pid'] != installed['pid']
            or coord['plain_marker'] != active+'_applied' or coord['plain_revision'] != installed['revision']):
        raise ValueError(f'{case}: mixed or unexpected assignment installer')
    if variant == 'A0':
        if (installed['revision'] != plain_selector.REVISION
                or installed['reference_speed_m_s'] != plain_selector.REFERENCE_SPEED_M_S
                or installed['overlap_radius_m'] != plain_selector.OVERLAP_RADIUS_M
                or installed['allocation_period_sim_s'] != plain_selector.ALLOCATION_PERIOD_SIM_S):
            raise ValueError(f'{case}: A0 parameters changed')
    elif any((e['variant'], e['revision'], e['session_id']) != (variant, 'exp05-f0-c0-v1', session)
             for e in (installed, *events['reference'])):
        raise ValueError(f'{case}: EXP-05 selector identity changed')

    decisions = events['traditional_real_decision']
    stages = events['exp04_candidates']
    if len(decisions) != 23 or len(stages) != (23 if config['frontier_variant']=='F1' else 0):
        raise ValueError(f'{case}: incomplete or unexpected frontier or decision evidence')
    for seq, d in enumerate(decisions, 1):
        obs = d['observed_state_and_candidates']
        if (d['sequence'] != seq or d['decision_id'] != seq or d['arm'] != 'traditional' or d['nn_forward_expected']
                or obs['joint_assignment_rule'] != 'maximum-participation-v1'
                or round(obs['sim_stamp'],9) != 20+5*seq):
            raise ValueError(f'{case}: invalid decision or original joint mask at {seq}')
        if stages:
            f = stages[seq-1]
            if (f['variant'] != 'F1' or f['decision_id'] != seq or f['map_version'] != obs['map_version']
                    or f['candidates'] != obs['candidates']):
                raise ValueError(f'{case}: F1 candidates differ from the received observation at {seq}')
    return variant, session, events


def analyze(case, *, maps, original, proof):
    from tools.exp05 import audit

    ready = read(case.parent/'ready'/f'{case.name}.json')
    runtime = check_runtime(case, ready, proof)
    variant, session, events = receipts(case, ready)

    def comparison_receipts(current, *, maps):
        if not maps or current != case:
            raise ValueError('Comparison receipts belong to a single map work order')
        return variant, session, events

    # EXP-05's original receipts() accepts only its F0 bootstrap. The shared
    # verifier still recomputes each assignment, mask, reservation and Nav2 UUID.
    with patch.object(audit, 'receipts', comparison_receipts):
        result = original(case, maps=maps)
    for row, event in zip(result['decisions'], events['exp04_candidates']):
        row['frontier_stages'] = event['stages']
    result.update(frontier_variant=ready['exp05_maps']['frontier_variant'], coordination_variant='C0',
                  runtime=runtime)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--evaluate', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    case = args.case.resolve().relative_to(ROOT)
    proof = check_exit(case)
    analysis = case.parent/f'analysis-{case.name}'/'summary.json'
    if args.evaluate:
        from tools.exp05 import audit
        verifier = partial(analyze, original=audit.analyze, proof=proof)
        with patch.object(maps_audit, 'scene_inputs', scene_inputs), patch.object(audit, 'analyze', verifier):
            maps_audit.evaluate(case, analysis, case.parent/'post-exit'/case.name)
        return
    if not (ROOT/analysis).exists():
        subprocess.run([sys.executable, '-B', 'tools/exp02/analyze.py', '--run', case,
                        '--calibration', 'local-runs/e02cal/run-20261210-140904/summary.json',
                        '--output', analysis.parent], cwd=ROOT, check=True)
    subprocess.run(['bash','net01/ros-python.sh','-m','tools.tb_compare.audit','--evaluate',case],
                   cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
