"""Decode completed central map captures for playback, in the Humble rootfs."""
import json
import sys
from pathlib import Path

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message

repo = Path('/mnt')
sys.path.insert(0, str(repo))
from tools.tb_t98.thresholds import load_ready_reference, sampled_map, measure


def export(task, path):
    folder = repo/'local-runs'/task
    slot, = json.loads((folder/'plan.json').read_text())['slots']
    case = slot['identity']
    proof = json.loads((folder/'post-exit'/case/'proof.json').read_text())
    if not proof['all_owners_writers_gone'] or not proof['copy_complete']:
        raise ValueError('Recording is not closed')
    reference = load_ready_reference(json.loads((folder/'ready'/f'{case}.json').read_text()),repo)
    capture = folder/case/'central-map-capture'
    times, scores, origins, resolutions, images = [], [], [], [], {}
    for s in json.loads((capture/'index.json').read_text())['samples']:
        grid = deserialize_message((capture/s['cdr_file']).read_bytes(),OccupancyGrid)
        result = measure(sampled_map(grid,reference),reference)
        images[f'grid{len(times)}'] = np.array(grid.data,dtype=np.int8).reshape(grid.info.height,grid.info.width)
        times.append(s['capture_node_sim_ns']/1e9)
        origins.append([grid.info.origin.position.x,grid.info.origin.position.y])
        resolutions.append(grid.info.resolution)
        scores.append(result['coverage'] if result['map_quality_valid'] else np.nan)
    np.savez_compressed(path, times=times, scores=scores, origins=origins, resolutions=resolutions, **images)
    print(len(times),'central receipts')


if __name__ == '__main__':
    export(*sys.argv[1:])
