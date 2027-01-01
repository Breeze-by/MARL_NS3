"""Build single-ROSOrin worlds and score recorded /tb1/map data inside ros.sh."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


ROOT = Path('/mnt')
sys.path.insert(0, str(ROOT))
CASES = ('x1f1a2', 'z1f1a2', 'w1f1a2')


def scene(case):
    from workspace.gz01.scene_launch import load_scene

    if case not in CASES:
        raise ValueError(case)
    return load_scene(ROOT / 'local-runs/e06maps/fixtures' / case[0] / 'scene.json')


def world(case, rate=.25, pace_trace=None, sectors=False, stop_session=None):
    from drive.model import model
    from workspace.gz01.scene_launch import GROUND_SURFACE, ODE_PHYSICS

    config = scene(case)
    root = ET.parse(config['world_path']).getroot()
    arena = root.find('world')
    ground = arena.find("model[@name='ground_plane']/link/collision")
    ground.append(ET.fromstring(GROUND_SURFACE))
    physics = ET.fromstring(ODE_PHYSICS)
    physics.find('real_time_factor').text = str(rate)
    hz = int(rate * 1000)
    physics.find('real_time_update_rate').text = str(hz if pace_trace is None else 0)
    if pace_trace is not None:
        # Deployment trials only. The world plugin replaces the relative
        # sleep in Gazebo Classic, leaving the 1 ms simulation step intact.
        solver = ET.SubElement(ET.SubElement(physics,'ode'),'solver')
        ET.SubElement(solver,'type').text = 'quick'
        ET.SubElement(solver,'sor').text = '0.9'
        if sectors and rate != 1.:
            raise ValueError('Sector pacing applies to 1x deployment only')
        binary = Path(__file__).parent/'pace/build'/(
            'librosorin_sector_pace.so' if sectors else 'librosorin_pace.so')
        if not binary.is_file():
            raise FileNotFoundError('Build the deployment clock with ./ros.sh bash nav/pace/build.sh')
        pace = ET.SubElement(arena, 'plugin', name='rosorin_pace', filename=str(binary))
        ET.SubElement(pace,'step_hz').text = str(hz)
        ET.SubElement(pace,'trace').text = str(pace_trace.resolve())
        if sectors:
            ET.SubElement(pace,'steps').text = str(pace_trace.resolve().with_name('physics-steps.csv'))
    arena.append(physics)
    if stop_session:
        plugin = Path(__file__).parent/'pace/build/libtb_server_stop.so'
        if not plugin.is_file():
            raise FileNotFoundError('Build the server stop plugin with ./ros.sh bash nav/pace/build.sh')
        stop = ET.SubElement(arena,'plugin',name='tb_server_stop',filename=str(plugin))
        ET.SubElement(stop,'session_id').text = str(stop_session)
    start = config['robots'][0]
    pose = "{x} {y} 0.01 0 0 {yaw}".format(**start)
    arena.append(ET.fromstring(model('tb1', pose=pose, use_ekf=True)))
    return ET.tostring(root, encoding='unicode')


def score(case, capture, start_ns, end_ns):
    """Use local map receipt times and the team's fixed reference and quality gates."""
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import deserialize_message
    from tools.analyze_t95_views import load_reference, measure, sampled_map

    config = scene(case)
    xy = [(r['x'], r['y']) for r in config['robots']]
    ref, edges = load_reference(config['world_path'], ROOT / 'assets/gazebo_models', xy)
    cells = int(ref.reference_free.sum())
    if (cells != round(config['reference_area_m2'] / ref.resolution**2)
            or edges != config['reference_boundary_connections']):
        raise ValueError('Original scene reference changed')
    capture = Path(capture)
    index = json.loads((capture / 'index.json').read_text())
    # Count only the last available frame at launch and subsequent receipts.
    selected = []
    previous = -1
    for seq, row in enumerate(index):
        stamp = row['capture_node_sim_ns']
        if stamp < previous or row['cdr_file'] != f'{seq:06d}.cdr':
            raise ValueError('Out-of-order map capture')
        previous = stamp
        if stamp > end_ns:
            break
        if stamp <= start_ns:
            selected.clear()
        selected.append(row)
    curve = []
    rejected = Counter()
    for row in selected:
        grid = deserialize_message((capture / row['cdr_file']).read_bytes(), OccupancyGrid)
        value = measure(sampled_map(grid, ref, xy[0]), ref)
        elapsed = max(0, row['capture_node_sim_ns'] - start_ns) / 1e9
        curve.append(dict(**row, elapsed_sim_s=elapsed, **value))
        if not value['map_quality_valid']:
            rejected.update(value['map_quality_warnings'] or ['insufficient_occupied_evidence'])
    valid = [row for row in curve if row['map_quality_valid']]

    def first(level):
        return next((row['elapsed_sim_s'] for row in valid if row['coverage'] >= level), None)

    t98 = first(.98)
    status = 'missing_data' if not valid else 'reached' if t98 is not None else 'not_reached'
    return dict(case=case, topic='/tb1/map', reference_cells=cells, start_ns=start_ns,
                end_ns=end_ns, status=status, T95_s=first(.95), T98_s=t98,
                samples=len(curve), quality_valid_samples=len(valid), quality_rejections=rejected,
                last_valid_coverage=valid[-1]['coverage'] if valid else None,
                max_valid_coverage=max((r['coverage'] for r in valid), default=None), curve=curve)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    build = modes.add_parser('world')
    build.add_argument('case', choices=CASES)
    build.add_argument('output', type=Path)
    build.add_argument('--rate', type=float, default=.25, choices=(.25,.5,.75,1.))
    build.add_argument('--deploy', choices=('uniform','sectors'), nargs='?', const='uniform')
    build.add_argument('--stop-session', type=int)
    offline = modes.add_parser('score')
    offline.add_argument('case', choices=CASES)
    offline.add_argument('capture', type=Path)
    offline.add_argument('start_ns', type=int)
    offline.add_argument('end_ns', type=int)
    args = parser.parse_args()
    if args.mode == 'world':
        with args.output.open('x') as stream:
            trace = args.output.with_name('pace.csv') if args.deploy else None
            stream.write(world(args.case, args.rate, trace, args.deploy=='sectors',args.stop_session))
    else:
        print(json.dumps(score(args.case, args.capture, args.start_ns, args.end_ns), allow_nan=False))
