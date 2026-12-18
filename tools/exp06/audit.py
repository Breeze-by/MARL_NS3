"""Audit an exited EXP-06 case with the EXP-05 selectors, metrics and output layout."""
import argparse
from hashlib import sha256
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.exp05 import maps_audit
from tools.exp05.maps_audit import read


def qualified_scene(scene, ready):
    """Use this run's sealed map qualification instead of a historical T95 run."""
    name = ready['physical_case_id']
    ref, variant = name[0], 'A' + name[1]
    task = Path(ready['case_relative_phase']).parent
    fixture = task / 'fixtures' / ref
    scene_path, qualification = fixture / 'scene.json', fixture / 'qualification.json'
    workorder = Path(ready['exp02']['workorder'])
    for source in (scene_path, qualification, workorder, Path(ready['scene_relative_phase'])):
        if sha256((ROOT / source).read_bytes()).hexdigest() != ready['exp02']['source_bindings'][str(source)]:
            raise ValueError(f'Sealed EXP-06 input changed: {source}')
    order = read(ROOT / workorder)
    expected = dict(reference=ref, assignment_variant=variant, map=scene['id'], scene_id=scene['id'])
    if (ref not in 'oxrhb' or variant not in ('A0', 'A2')
            or ready['exp05_maps'] != expected or order['exp05_maps'] != expected
            or ready['exp02']['phase'] != 'exp06_maps_exploration' or ready['map'] != scene['id']
            or not ready['network']['direct_reference'] or ready['network']['ros_delay']['condition'] != 'A0'
            or ready['fixed_seeds']['network_seed'] != 2026124100
            or ready['network']['native_rng_seed'] != 2026124100
            or ready['evaluation']['task_window_g'] != [20, 140]):
        raise ValueError('Unregistered map, assignment, transport, seed or time window')

    q = read(ROOT / qualification)
    original = read(ROOT / scene_path)
    starts = [[r['x'], r['y'], r['yaw']] for r in scene['robots']]
    world = ROOT / scene['world_relative_phase']
    if not (q['qualified'] and q['scene_relative_phase'] == str(scene_path)
            and scene == dict(original, maximum_autonomy_sim_s=120, maximum_decisions=23)
            and q['world_relative_phase'] == scene['world_relative_phase']
            and sha256(world.read_bytes()).hexdigest() == scene['world_sha256'] == ready['world_sha256']
            and starts == q['starts'] == ready['common_start_xy_yaw'] and all(yaw == 0 for _, _, yaw in starts)
            and q['physics_seed'] == scene['physics_seed'] == ready['fixed_seeds']['physics_seed']
            and q['reference_cells'] == ready['reference']['cells'] == round(scene['reference_area_m2'] / .0025)
            and q['reference_boundary_connections'] == scene['reference_boundary_connections']):
        raise ValueError('World, initial poses, physics or free-space reference differs from qualification')
    return argparse.Namespace(world=world, assets=ROOT / 'assets/gazebo_models', central_capture=None,
                              positions=';'.join(f'{x},{y}' for x, y, _ in starts), budget_s=120.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--evaluate', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    case = args.case.resolve().relative_to(ROOT)
    post = case.parent / 'post-exit' / case.name
    proof = read(ROOT / post / 'proof.json')
    if not (proof['all_owners_writers_gone'] and proof['copy_complete']):
        raise ValueError('Require post-exit closure and completed evidence copy')
    analysis = case.parent / f'analysis-{case.name}' / 'summary.json'
    if args.evaluate:
        # Keep the original assignment audit, reference reconstruction, three
        # coverage views, two-second AUC gate and UUID evidence together.
        with patch.object(maps_audit, 'scene_inputs', qualified_scene):
            maps_audit.evaluate(case, analysis, post)
        return
    if not (ROOT / analysis).exists():
        subprocess.run([sys.executable, '-B', 'tools/exp02/analyze.py', '--run', case,
                        '--calibration', 'local-runs/e02cal/run-20261210-140904/summary.json',
                        '--output', analysis.parent], cwd=ROOT, check=True)
    subprocess.run(['bash', 'net01/ros-python.sh', '-m', 'tools.exp06.audit',
                    '--evaluate', case], cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
