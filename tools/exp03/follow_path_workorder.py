#!/usr/bin/env python3
"""Build an S01 FollowPath workorder from the archived i2 inputs, without ROS."""

import argparse
from itertools import pairwise
import json
import math
from pathlib import Path
import sys


REPO = Path(__file__).resolve().parents[2]
if not __package__:
    sys.path.insert(0, str(REPO))

from tools.exp02.scenarios import (
    GOAL_TOLERANCE, STATIC_MARGIN, point_rect_distance, read_collision_boxes, segment_rect_distance,
)
from tools.exp03.intersection_workorder import build as build_intersection
from tools.exp03.resource_leasing import FRAME, RADIUS_M


SOURCE = Path('local-runs/e03c1')
WORKORDER = SOURCE / 'workorders/i2.json'
SCENE = SOURCE / 'scenes/i2.json'
READY = SOURCE / 'ready/i2.json'
VERSION = 'exp03-follow-path-v1'
TUBE_RADIUS_M = 0.12
# Axis, via pose, exit pose. All poses are in merge_map, with yaw in radians.
CROSSINGS = {
    '4': (0, (0.0, 0.11, 0.0), (1.10, 0.11, 0.0)),
    '5': (1, (-0.11, 0.0, math.pi / 2), (-0.11, 1.10, 0.0)),
}


def crossing_witness(goal, start, waypoints, axis, resource, walls):
    centerline = [start, *(pose[:2] for pose in waypoints)]
    via, exit_pose = centerline[1:]
    minimum_wall = min(segment_rect_distance(a, b, wall)
                       for a, b in pairwise(centerline) for wall in walls)
    wall_reserve = minimum_wall - STATIC_MARGIN - TUBE_RADIUS_M
    start_gap = point_rect_distance(start, resource)
    exit_gap = exit_pose[axis] - resource[axis + 2]
    exit_reserve = exit_gap - RADIUS_M - GOAL_TOLERANCE - TUBE_RADIUS_M
    if (start[axis] >= resource[axis] or point_rect_distance(via, resource) != 0
            or start_gap <= RADIUS_M + TUBE_RADIUS_M or exit_reserve <= 0 or wall_reserve <= 0):
        raise ValueError(f'{goal["robot"]}: S01 crossing fails its static staging, exit or wall envelope')
    return dict(robot=goal['robot'], release_g=goal['release_g'], static_waypoints=centerline,
                nominal_length_m=round(sum(math.dist(a, b) for a, b in pairwise(centerline)), 6),
                minimum_wall_m=round(minimum_wall, 6),
                wall_reserve_after_static_margin_and_tube_m=round(wall_reserve, 6),
                nominal_staging_center_to_resource_m=round(start_gap, 6),
                goal_resource_clearance_m={'intersection': round(exit_gap, 6)},
                exit_reserve_after_body_goal_tolerance_and_tube_m=round(exit_reserve, 6))


def build(variant='C1'):
    workorder = json.loads((REPO / WORKORDER).read_text())
    scene = json.loads((REPO / SCENE).read_text())
    seeds = json.loads((REPO / READY).read_text())['fixed_seeds']
    world = scene['world_relative_phase']
    walls = read_collision_boxes(REPO / world)
    resource, = (row['bounds'] for row in workorder['resources'] if row['id'] == 'intersection')
    goals = workorder['goals']
    # Reuse the existing compiler so both arms have the same routes and differ in solver order.
    build_intersection(workorder, variant)
    staging = {goal['robot']: (goal['x'], goal['y']) for goal in goals[:3]}
    witnesses = [row for row in workorder['geometry_witness'] if row['release_g'] == 25]
    segments, changes = {}, {}
    for goal_id, (axis, via, exit_pose) in CROSSINGS.items():
        goal = goals[int(goal_id) - 1]
        waypoints = [list(via), list(exit_pose)]
        exit_x, exit_y, exit_yaw = exit_pose
        zone = goal.pop('endpoint_zone')
        if not (zone[0] <= exit_x <= zone[2] and zone[1] <= exit_y <= zone[3]):
            raise ValueError(f'{goal["robot"]}: exact exit falls outside the original endpoint zone')
        changes[goal_id] = dict(original_pose=[goal['x'], goal['y'], goal['yaw']],
                                original_zone=zone, exact_exit_pose=list(exit_pose))
        goal.update(x=exit_x, y=exit_y, yaw=exit_yaw)
        segments[goal_id] = dict(waypoints=waypoints, tube_radius_m=TUBE_RADIUS_M)
        witnesses.append(crossing_witness(goal, staging[goal['robot']], waypoints, axis, resource, walls))

    workorder.pop('physical_case_id')
    workorder.update(
        source_scenario_id=workorder['scenario_id'], scenario_id='S01-exp03-follow-path',
        follow_path=dict(version=VERSION, frame=FRAME, segments=segments),
        geometry_witness=witnesses,
        zone_validation=[row for row in workorder['zone_validation'] if row['release_g'] == 25],
        endpoint_contract='Original G25 zone resolution. G55 uses exact sealed FollowPath exits.',
        exp03_follow_path_static=dict(
            source_workorder=str(WORKORDER), scene=str(SCENE), ready=str(READY), world=world,
            sealed_world_sha256=scene['world_sha256'],
            start_poses=scene['robots'], fixed_seeds=seeds, endpoint_changes=changes,
            static_wall_clearance_m=STATIC_MARGIN, tracking_tube_radius_m=TUBE_RADIUS_M,
            lease_body_radius_m=RADIUS_M, nav2_xy_goal_tolerance_m=GOAL_TOLERANCE,
            scope=('Continuous nominal centerlines checked against the sealed SDF wall boxes. '
                   'The live parked pose, connector, map, peer clearance, tracking and stop '
                   'require independent run-time validation.')),
    )
    return workorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--variant', choices=('C1', 'C2'), default='C1')
    args = parser.parse_args()
    workorder = build(args.variant)
    with args.output.open('x') as stream:
        json.dump(workorder, stream, indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
