"""Read a closed ROS bag to locate attempted fixed goals in each robot's map."""

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools'))
from analyze_t95_views import map_records


def inspect(message, target, spawn, radius):
    x, y, yaw = spawn
    cx, sy = math.cos(yaw), math.sin(yaw)
    dx, dy = target[0] - x, target[1] - y
    local = (cx * dx + sy * dy, -sy * dx + cx * dy)
    origin = message.info.origin
    q = origin.orientation
    grid_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    cg, sg = math.cos(grid_yaw), math.sin(grid_yaw)
    ox, oy = origin.position.x, origin.position.y
    scale = message.info.resolution
    gx, gy = local[0] - ox, local[1] - oy
    col, row = math.floor((cg * gx + sg * gy) / scale), math.floor((-sg * gx + cg * gy) / scale)
    grid = np.asarray(message.data).reshape(message.info.height, message.info.width)
    if 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]:
        value = int(grid[row, col])
    else:
        value = None
    rows, cols = np.where(grid == 0)
    gx, gy = (cols + .5) * scale, (rows + .5) * scale
    lx, ly = ox + cg * gx - sg * gy, oy + sg * gx + cg * gy
    wx, wy = x + cx * lx - sy * ly, y + sy * lx + cx * ly
    distance = np.hypot(wx - target[0], wy - target[1])
    indexes = np.argsort(distance, kind='stable')
    nearby = [dict(world_xy=[round(float(wx[i]), 6), round(float(wy[i]), 6)],
                   distance_m=round(float(distance[i]), 6))
              for i in indexes[:12] if distance[i] <= radius]
    stamp = message.header.stamp
    return dict(source_map_stamp=stamp.sec + stamp.nanosec / 1e9, local_xy=local,
                grid_resolution=scale, grid_origin_xy_yaw=[ox, oy, grid_yaw], row=row, column=col,
                cell_value=value, closest_known_free=nearby)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--radius', type=float, default=1.5)
    args = parser.parse_args()
    run = args.run
    if not (run / 'result.json').is_file() or not run.with_name(run.name + '.host-exit.json').is_file():
        raise RuntimeError('Bag inspection requires original host and run closure')
    ready = json.loads((run.parent / 'ready' / (run.name + '.json')).read_text())
    order = json.loads((REPO / ready['exp02']['workorder']).read_text())
    robots = dict(zip(('tb1', 'tb2', 'tb3'), ready['common_start_xy_yaw']))
    goals = order['goals']
    deadlines = [max(25, 5 * math.ceil(goal['release_g'] / 5)) for goal in goals]
    snapshots = [None] * len(goals)
    for stamp, topic, body in map_records(run / 'bag'):
        if not deadlines or stamp > max(deadlines):
            break
        for i, goal in enumerate(goals):
            if topic == f'/{goal["robot"]}/map' and stamp <= deadlines[i]:
                snapshots[i] = stamp, body
    for goal, deadline, received in zip(goals, deadlines, snapshots):
        result = dict(goal=goal, planned_g=deadline, scope='Last robot map sample stored by R bag at or before planned slot')
        if received:
            receipt, body = received
            message = deserialize_message(body, OccupancyGrid)
            result.update(bag_receipt_g=receipt,
                          **inspect(message, (goal['x'], goal['y']), robots[goal['robot']], args.radius))
        else:
            result['status'] = 'no_recorded_map'
        print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
