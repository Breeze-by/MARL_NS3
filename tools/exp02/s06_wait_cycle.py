#!/usr/bin/env python3
"""Prepare an S06 induced-wait case from the S04 open hall without starting ROS.

The workorder records explicit injected resource owners and which waits they
block. The separate EXP-02 motion-hold adapter supplies UUID-bound command
inhibition. The analyzer checks the claim against actual Nav2, consumed-command,
and independent Gazebo poses before it counts a test-induced cycle.
"""

import argparse
from itertools import combinations
import json
import math
from pathlib import Path


SCHEMA = "exp02-s06-induced-wait-v1"
ROBOTS = ("tb1", "tb2", "tb3")
STARTS = {"tb1": (-1.45, .65), "tb2": (1.45, .65), "tb3": (0., -1.35)}
RESOURCES = {"west": (-2.60, -.22, -.75, 1.70), "east": (.75, -.22, 2.60, 2.15),
             "south": (-.72, -2.20, 1.45, -.65)}
OWNED = dict(zip(ROBOTS, RESOURCES))
REQUESTED = dict(zip(ROBOTS, ("east", "south", "west")))
TARGETS = {"tb1": (1.70, 1.80), "tb2": (1.00, -1.67), "tb3": (-2.39, .10)}
GOAL_G = 35.
HOLD_G = 35.5
RELEASE_G = {"tb1": 44., "tb2": 44., "tb3": 41.5}


def fixture(base_scene, walls, arm):
    if __package__:
        from .scenarios import point_rect_distance, point_segment_distance, segment_rect_distance
    else:
        from scenarios import point_rect_distance, point_segment_distance, segment_rect_distance

    if base_scene["category"] != "dispersal-hall":
        raise ValueError("Use the generated S04 open dispersal hall")
    scenario = f"S06-induced-{arm}"
    walls_at_starts = [min(point_rect_distance(STARTS[r], rect) for rect in walls) for r in ROBOTS]
    min_pair = min(math.dist(a, b) for a, b in combinations(STARTS.values(), 2))
    owners = {region: robot for robot, region in OWNED.items()}
    holds, goals, witness = [], [], []
    for robot in ROBOTS:
        target, resource = TARGETS[robot], REQUESTED[robot]
        x0, y0, x1, y1 = RESOURCES[resource]
        holder_distance = math.dist(target, STARTS[owners[resource]])
        segment_clearance = min(segment_rect_distance(STARTS[robot], target, r) for r in walls)
        peer_clearance = min(point_segment_distance(STARTS[p], STARTS[robot], target)
                             for p in ROBOTS if p != robot)
        if not (x0 < target[0] < x1 and y0 < target[1] < y1 and holder_distance >= 1.
                and segment_clearance > .36 and peer_clearance > .55):
            raise ValueError(f"{robot}: S06 route failed the static geometry checks")
        goals.append(dict(goal_id=f"s06-{robot}-request", robot=robot, x=target[0], y=target[1],
                          yaw=0., release_g=GOAL_G))
        holds.append(dict(id=f"s06-{robot}-hold", robot=robot, goal_id=goals[-1]["goal_id"],
                          resource=resource, start_g=HOLD_G, release_g=RELEASE_G[robot]))
        witness.append(dict(robot=robot, release_g=GOAL_G, static_waypoints=[STARTS[robot], target],
                            min_wall_distance_m=segment_clearance, min_parked_peer_m=peer_clearance,
                            requested_endpoint_holder_separation_m=holder_distance))
    scene = dict(base_scene, id=f"exp02-{scenario}", robots=[
        dict(name=r, x=STARTS[r][0], y=STARTS[r][1], yaw=0.) for r in ROBOTS],
        spawn_clearance_m=walls_at_starts, minimum_spawn_pair_m=min_pair,
        source_provenance=dict(base_scene["source_provenance"], source_scene_id=base_scene["id"]),
        qualification="Open hall diagnostic geometry. Dynamic goal admission requires actual evidence.")
    order = dict(
        scenario_id=scenario, mode="fixed", frame_id="merge_map", start_g=20., end_g=140.,
        goals=goals, resources=[dict(id=k, bounds=v) for k, v in RESOURCES.items()],
        geometry_witness=witness, motion_holds=dict(version="exp02-motion-hold-v1", robots=ROBOTS, holds=holds),
        s06_induced_wait=dict(version=SCHEMA, arm=arm, owners=owners,
                              blocking_hold_ids=[h["id"] for h in (holds if arm == "cycle" else holds[:1])],
                              control_scope="Three staggered physical holds in both arms. "
                                            "Single is a graph-detector control only.",
                              min_cycle_sim_s=5., max_motion_m=.05, pose_gap_sim_s=.30,
                              driver_gap_sim_s=.30, occupancy_margin_m=.02, min_body_gap_m=.05))
    return scene, order


def staged_fixture(base_scene, walls, arm):
    """Add local mapping moves, then request bounded sectors in the other regions."""
    if __package__:
        from .scenarios import (BODY_SWEEP, GOAL_TOLERANCE, HQ_PEER_RADIUS, LOCALIZATION_XY,
                                MAX_SPEED, point_rect_distance, point_segment_distance, rect_distance)
    else:
        from scenarios import (BODY_SWEEP, GOAL_TOLERANCE, HQ_PEER_RADIUS, LOCALIZATION_XY,
                               MAX_SPEED, point_rect_distance, point_segment_distance, rect_distance)

    stage = {
        "tb1": ((-2.048, 1.106), (-2.08, 1.04, -1.94, 1.18)),
        "tb2": ((2.07, 1.18), (1.96, 1.06, 2.08, 1.22)),
        "tb3": ((.89, -1.62), (.75, -1.66, .91, -1.47)),
    }
    main = {
        "tb1": ((.91, 1.25), (.80, .07, .96, 1.89)),
        "tb2": ((-.40, -1.40), (-.60, -1.87, -.25, -.97)),
        "tb3": ((-1.10, .25), (-1.23, -.16, -.80, .29)),
    }
    stage_g, main_g, hold_g = 25., 55., 55.5
    release = {"tb1": 64., "tb2": 64., "tb3": 61.5}
    scene, order = fixture(base_scene, walls, arm)
    # Effective planar chassis sweep, Nav2's goal tolerance and the independent
    # S06 occupancy margin. The actual approach and settled pose are measured.
    body_containment = BODY_SWEEP + GOAL_TOLERANCE + order["s06_induced_wait"]["occupancy_margin_m"]
    # Idle-body gate 0.55 m plus terminal tolerance, 0.5 s pre-hold travel
    # at 0.26 m/s, and 0.05 m relative-pose margin.
    endpoint_peer_margin = HQ_PEER_RADIUS + GOAL_TOLERANCE + (hold_g - main_g) * MAX_SPEED + LOCALIZATION_XY

    def corners(rect):
        return [(x, y) for x in rect[::2] for y in rect[1::2]]

    owners = order["s06_induced_wait"]["owners"]
    witness, goals = [], []
    for (phase, at_g, points) in (("pre_map", stage_g, stage), ("induced_wait", main_g, main)):
        for robot in ROBOTS:
            xy, zone = points[robot]
            resource = OWNED[robot] if phase == "pre_map" else REQUESTED[robot]
            bounds = RESOURCES[resource]
            if not (bounds[0] < zone[0] < zone[2] < bounds[2]
                    and bounds[1] < zone[1] < zone[3] < bounds[3]
                    and point_rect_distance(xy, zone) == 0):
                raise ValueError(f"{robot}: {phase} endpoint zone leaves {resource}")
            wall = min(rect_distance(zone, rect) for rect in walls)
            premap = phase == "pre_map"
            a = STARTS[robot] if premap else stage[robot][0]
            witness_row = dict(robot=robot, phase=phase, release_g=at_g, resource=resource,
                               static_waypoints=[a, xy], zone_bounds=zone, minimum_zone_wall_m=wall)
            if premap:
                path_bounds = (min(a[0], zone[0]), min(a[1], zone[1]),
                               max(a[0], zone[2]), max(a[1], zone[3]))
                margin = min(path_bounds[0]-bounds[0], path_bounds[1]-bounds[1],
                             bounds[2]-path_bounds[2], bounds[3]-path_bounds[3])
                if margin < body_containment or wall < body_containment:
                    raise ValueError(f"{robot}: pre-map center envelope cannot retain the owner footprint")
                witness_row.update(owner_center_envelope_margin_m=margin,
                                   minimum_nominal_motion_m=point_rect_distance(a, zone))
            else:
                holder_zone = stage[owners[resource]][1]
                endpoint_gap = rect_distance(zone, holder_zone)
                if endpoint_gap < endpoint_peer_margin or wall < .50:
                    raise ValueError(f"{robot}: main zone is too close to its staged holder or wall")
                witness_row.update(holder=owners[resource],
                                   minimum_endpoint_to_holder_zone_m=endpoint_gap,
                                   nominal_centerline_minimum_to_staged_peers_m=min(
                                       point_segment_distance(q, a, xy) for peer in ROBOTS if peer != robot
                                       for q in corners(stage[peer][1])))
            witness.append(witness_row)
            goals.append(dict(goal_id=f"s06-{robot}-{'premap' if premap else 'request'}",
                              robot=robot, x=xy[0], y=xy[1], yaw=0., release_g=at_g,
                              endpoint_zone=list(zone)))
    if min(rect_distance(a[1], b[1]) for a, b in combinations(main.values(), 2)) < .80:
        raise ValueError("S06 main endpoint zones violate the 0.80 m assignment separation")
    scenario = f"{order['scenario_id']}-v2"
    scene.update(id=f"exp02-{scenario}")
    order.update(scenario_id=scenario, goals=goals, geometry_witness=witness,
                 target_calibration=dict(
                     revision="v2",
                     failed_baseline="e02lab/c6ar",
                     failed_baseline_log="local-runs/e02lab/c6ar/controller/allocation-events.jsonl",
                     failed_slot_g=35.,
                     failed_baseline_evidence="All three own cells unknown and peer endpoints allowed. "
                                              "The allocator recorded no reservations or requests.",
                     sealed_bag_receipt_check=dict(
                         bag="local-runs/e02lab/c6ar/bag",
                         g25_stage_own_free_center_counts=dict(zip(ROBOTS, (7, 5, 13))),
                         g25_stage_own_map_receipt_g=dict(zip(ROBOTS, (23.95, 23.78, 24.0))),
                         g55_main_central_free_center_counts=dict(zip(ROBOTS, (82, 123, 65))),
                         g55_main_central_map_receipt_g=54.01,
                         scope="Retrospective c6ar baseline, with the same starts and world. "
                               "Main endpoints were free in the central map and unknown in each "
                               "requester's own map. v2 must still activate shared navigation."),
                     premap_owner_center_margin_required_m=body_containment,
                     simultaneous_request_to_staged_holder_zone_min_m=endpoint_peer_margin,
                     scope="Three in-zone pre-map tasks seed the shared map. Endpoints are selected "
                           "from received maps under the original admission rules."))
    for hold in order["motion_holds"]["holds"]:
        hold.update(start_g=hold_g, release_g=release[hold["robot"]])
    return scene, order


def main():
    from scenarios import REPO, read_collision_boxes

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-scene", required=True, type=Path, help="S04-dispersed scene.json")
    parser.add_argument("--output", required=True, type=Path, help="new output directory")
    parser.add_argument("--arm", choices=("cycle", "single"), default="cycle",
                        help="single retains three physical holds and declares one blocking resource request")
    parser.add_argument("--revision", choices=("v1", "v2"), default="v1",
                        help="v2 first maps inside each owner zone, then requests bounded destinations")
    args = parser.parse_args()
    base = json.loads(args.source_scene.read_text())
    walls = read_collision_boxes(REPO / base["world_relative_phase"])
    build = staged_fixture if args.revision == "v2" else fixture
    scene, order = build(base, walls, args.arm)
    args.output.mkdir(parents=True, exist_ok=False)
    for name, value in (("scene.json", scene), ("fixed-goals.json", order)):
        with (args.output / name).open("x") as stream:
            json.dump(value, stream, indent=2, sort_keys=True)
            stream.write("\n")


if __name__ == "__main__":
    main()
