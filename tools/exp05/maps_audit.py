"""Post-exit EXP-05 map diagnostics. Run from the host with a completed case directory."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'local-runs/base26-v2'


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(value, stream, allow_nan=False, indent=2)
        stream.write('\n')


def scene_inputs(scene, ready):
    config = ready['exp05_maps']
    ref = config['reference']
    historical = read(BASE / 'scenes' / f'{ref}.json')
    expected = read(BASE / 'post-exit' / ref / 'T95/result.json')
    positions = [[r['x'], r['y'], r['yaw']] for r in scene['robots']]
    if (any(scene[k] != historical[k] for k in ('id', 'world_relative_phase', 'world_sha256', 'robots'))
            or positions != ready['common_start_xy_yaw'] or any(yaw for _, _, yaw in positions)
            or ready['reference']['cells'] != expected['reference_free_cells']):
        raise ValueError(f'Scene or reference differs from {ref}')
    return argparse.Namespace(world=ROOT / scene['world_relative_phase'], assets=ROOT / 'assets/gazebo_models',
                              positions=';'.join(f'{x},{y}' for x, y, _ in positions),
                              budget_s=scene['maximum_autonomy_sim_s'], central_capture=None)


def evaluate(case, analysis, post):
    # Inside the existing ROS Python environment, using the recorded run only.
    from tools import analyze_t95_views
    from tools.exp03 import rooms_compare
    from tools.exp04 import gains
    from tools.exp05 import audit

    task, name = case.parent, case.name
    ready = read(task / 'ready' / f'{name}.json')
    scene = read(ROOT / ready['scene_relative_phase'])
    args = scene_inputs(scene, ready)
    args.case, args.output = case, post / 'T95'
    checked = audit.analyze(case, maps=True)
    if not (args.output / 'result.json').exists():
        analyze_t95_views.analyze(args)
    t95 = read(args.output / 'result.json')
    gain = gains.analyze(case)
    if not (t95['reference_free_cells'] == gain['reference_cells'] == ready['reference']['cells']
            and t95['boundary_connected_cells'] == scene['reference_boundary_connections']):
        raise ValueError('T95 and gain reference mismatch')
    summary, _ = rooms_compare.arm(case, analysis, args.output / 'central_merged.csv')
    views = {}
    for name_view, view in t95['views'].items():
        metrics, _ = rooms_compare.coverage_metrics(args.output / f'{name_view}.csv', summary['full_window'])
        views[name_view] = dict(metrics, status=view['status'], missing_sources=view['missing_sources'])
    checked.update(reference=ready['exp05_maps']['reference'], map=ready['map'],
                   world=scene['world_relative_phase'], reference_cells=t95['reference_free_cells'],
                   reference_area_m2=t95['reference_free_area_m2'], starts=ready['common_start_xy_yaw'],
                   fixed_seeds=ready['fixed_seeds'], views=views, gains=gain['summary'],
                   shared_navigation=read(analysis)['exploration']['shared_navigation'])
    for key in ('full_window', 'coverage', 'minimum_base_clearance_m', 'contact', 'drive'):
        checked[key] = summary[key]
    save(task / 'gains' / f'{name}.json', gain)
    save(task / 'audit' / f'{name}.json', checked)
    print(name, checked['reference'], checked['variant'], json.dumps({
        k: checked[k] for k in ('reference_cells', 'full_window', 'coverage', 'minimum_base_clearance_m',
                                'contact', 'totals', 'gains')}, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--evaluate', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    case = args.case.resolve().relative_to(ROOT)
    task, name = case.parent, case.name
    post = task / 'post-exit' / name
    proof = read(ROOT / post / 'proof.json')
    if not (proof['all_owners_writers_gone'] and proof['copy_complete']):
        raise ValueError('Require post-exit closure and completed evidence copy')
    analysis = task / f'analysis-{name}' / 'summary.json'
    if args.evaluate:
        evaluate(case, analysis, post)
        return
    if not (ROOT / analysis).exists():
        subprocess.run([sys.executable, '-B', 'tools/exp02/analyze.py', '--run', case,
                        '--calibration', 'local-runs/e02cal/run-20261210-140904/summary.json',
                        '--output', analysis.parent], cwd=ROOT, check=True)
    subprocess.run(['bash', 'net01/ros-python.sh', '-m', 'tools.exp05.maps_audit',
                    '--evaluate', case], cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
