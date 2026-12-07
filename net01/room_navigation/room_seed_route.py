"""Recover only an observed self-body-artifact seed on ROS-direct V4."""

import math
import os

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import TransformException

from multi_robot_exploration.observations import project_local_navigation
from peer_keepout import mask_xy
from seed_bridge import seed_bridge
from seed_connection_ros import self_body_exclusions, yaw
import shared_navigation_map


REVISION = 'room-seed-route-v2'
BLOCKED_REASON = 'no_trusted_connection_to_original_free'
MAX_LOCAL_COST_AGE_S = 1.0
# The observed 1.25 sim-s update cadence makes a predecision sample older than 1 sim-s.
MAX_GLOBAL_COST_AGE_S = 2.0
MAX_OWN_MAP_AGE_S = shared_navigation_map.MAX_SOURCE_AGE_SIM_S
PEER_CLEARANCE_M = .55


def known_cost(cost):
    return (cost >= 0) & (cost < 99)


def recover_seed_bridge(shared, own, raw_own, shared_inflated, own_inflated,
                        local_cost, global_cost, seed, pose, peers, cost_age_s):
    """Read private views and return only the original bounded connector cells."""
    raw_shared = shared['cells']
    resolution, origin = shared['resolution'], shared['origin']
    combined = np.where(known_cost(global_cost), local_cost, -1)
    approved = self_body_exclusions(raw_shared, raw_own, combined, resolution, origin, pose)
    rows, columns = np.indices(raw_shared.shape)
    x = origin[0] + (columns + .5) * resolution
    y = origin[1] + (rows + .5) * resolution
    for peer in peers:
        approved &= np.hypot(x - peer[0], y - peer[1]) >= PEER_CLEARANCE_M + resolution / math.sqrt(2)
    if not np.any(approved):
        return None, {'reason': 'no_peer_clear_observed_self_body_cells'}
    route_shared, route_own = raw_shared.copy(), own.copy()
    route_shared[approved] = 0
    route_own[approved & (own == 100)] = 0
    if route_shared[seed] != 0 or route_own[seed] != 0 or raw_own[seed] != 0:
        return None, {'reason': 'seed_without_raw_known_free_evidence'}

    connection, facts = seed_bridge(route_shared, route_own, shared_inflated, own_inflated, combined,
                                    seed, resolution, cost_age_s, origin, pose, peers,
                                    peer_clearance=PEER_CLEARANCE_M, allow_soft_cost=True)
    facts['approved_cells'] = np.argwhere(approved).tolist()
    if connection is None:
        return None, facts
    if not any(approved[cell] for cell in connection):
        return None, dict(facts, reason='connector_did_not_use_observed_self_body_cells')
    exact_length = facts['path_length_m'] + math.dist(pose[:2], (x[seed], y[seed]))
    if exact_length > facts['limit_m']:
        return None, dict(facts, reason='connector_exceeded_original_limit', pose_to_exit_m=exact_length)
    return connection, dict(facts, pose_to_exit_m=exact_length,
                            approved_connector_cells=[list(cell) for cell in connection if approved[cell]])


def observed_costmap(node, robot, entry, shared, pose, max_age_s):
    """Project a fresh actual Nav2 grid with its original source-time TF."""
    if entry is None:
        return None, {'reason': 'missing_costmap', 'max_age_s': max_age_s}
    grid, receipt = entry
    stamp = grid.header.stamp.sec + grid.header.stamp.nanosec / 1e9
    now = node.now()
    age = max(now - stamp, now - receipt)
    facts = dict(source_sim=stamp, receipt_sim=receipt, frame=grid.header.frame_id, age_s=age, max_age_s=max_age_s)
    if not 0 <= now - stamp <= max_age_s or not 0 <= now - receipt <= max_age_s:
        return None, dict(facts, reason='stale_or_future_costmap')
    try:
        stamped = node.tf[robot].lookup_transform(grid.header.frame_id, 'merge_map',
                                                 Time.from_msg(grid.header.stamp))
    except TransformException:
        return None, dict(facts, reason='source_time_tf_unavailable')
    transform = stamped.transform
    local_from_shared = (transform.translation.x, transform.translation.y, yaw(transform.rotation))
    origin = grid.info.origin
    origin_yaw = yaw(origin.orientation)
    px, py = mask_xy(pose, local_from_shared)
    dx, dy = px - origin.position.x, py - origin.position.y
    col = math.floor((math.cos(origin_yaw) * dx + math.sin(origin_yaw) * dy) / grid.info.resolution)
    row = math.floor((-math.sin(origin_yaw) * dx + math.cos(origin_yaw) * dy) / grid.info.resolution)
    cells = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
    cost = int(cells[row, col]) if 0 <= row < grid.info.height and 0 <= col < grid.info.width else -1
    facts.update(exact_pose_cost=cost, local_from_shared=local_from_shared,
                 tf_stamp=[stamped.header.stamp.sec, stamped.header.stamp.nanosec])
    if not known_cost(cost):
        return None, dict(facts, reason='exact_pose_cost_unknown_or_inscribed')
    return project_local_navigation(cells, grid.info.resolution,
                                    (origin.position.x, origin.position.y, origin_yaw), local_from_shared, shared), facts


def install_before_shared_navigation(node):
    """Wrap the original seed function captured by staged shared navigation."""
    allocator = node.allocator
    global_costmaps = {}
    original = allocator.seed_connection
    last_seed_event = None
    record = node.record

    def receive_global(message, robot):
        with node.lock:
            global_costmaps[robot] = (message, node.now())

    def observe(event):
        nonlocal last_seed_event
        if event['kind'] == 'gz01_seed_connection':
            last_seed_event = event
        return record(event)

    def connect(robot, shared, own, shared_inflated, own_inflated, seed, **kwargs):
        nonlocal last_seed_event
        last_seed_event = None
        connection = original(robot, shared, own, shared_inflated, own_inflated, seed, **kwargs)
        state = allocator.robots[robot]
        if (connection is not None or not node.shared_navigation_map_active or state.state != 'idle'
                or last_seed_event is None or last_seed_event['reason'] != BLOCKED_REASON
                or (last_seed_event['robot'], last_seed_event['decision_id'], last_seed_event['shared_version'])
                != (robot, allocator.decision_id, shared['version'])):
            return connection

        now = node.now()
        pose_age = now - state.stamp
        common = dict(robot=robot, sim=now, decision_id=allocator.decision_id, revision=REVISION,
                      pose_age_s=pose_age,
                      original_reason=BLOCKED_REASON, shared_version=shared['version'], seed=list(seed))
        grid = node.local_maps.get(robot)
        own_source = None if grid is None else grid.header.stamp.sec + grid.header.stamp.nanosec / 1e9
        common['own_source_sim'] = own_source
        if not 0 <= pose_age <= 2.0 or own_source is None or not 0 <= now - own_source <= MAX_OWN_MAP_AGE_S:
            record(dict(kind='room_seed_route_decision', **common, reason='unqualified_pose_or_raw_own_source'))
            return None
        local, local_facts = observed_costmap(node, robot, node.navigation_costmaps.get(robot), shared, state.pose,
                                             MAX_LOCAL_COST_AGE_S)
        global_grid, global_facts = observed_costmap(node, robot, global_costmaps.get(robot), shared, state.pose,
                                                   MAX_GLOBAL_COST_AGE_S)
        common.update(local_costmap=local_facts, global_costmap=global_facts)
        if local is None or global_grid is None:
            record(dict(kind='room_seed_route_decision', **common, reason='unqualified_dynamic_costmaps'))
            return None
        raw_own = node.local_navigation_grid(robot, shared)
        if raw_own is None:
            record(dict(kind='room_seed_route_decision', **common, reason='raw_own_navigation_unavailable'))
            return None
        peers = [peer.pose for name, peer in allocator.robots.items() if name != robot]
        recovered, facts = recover_seed_bridge(shared, own, raw_own, shared_inflated, own_inflated, local, global_grid,
                                              seed, state.pose, peers, local_facts['age_s'])
        record(dict(kind='room_seed_route_decision', **common, **facts, connection_cells=recovered))
        return recovered

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {robot: f'/{robot}/global_costmap/costmap' for robot in allocator.robots}
    for robot, topic in topics.items():
        node.subscriptions_kept.append(node.create_subscription(
            OccupancyGrid, topic, lambda message, name=robot: receive_global(message, name), qos))
    node.record = observe
    allocator.seed_connection = connect
    record(dict(kind='room_seed_route_v2_applied', sim=node.now(), revision=REVISION, pid=os.getpid(),
                global_costmap_topics=topics, local_costmap_max_age_sim_s=MAX_LOCAL_COST_AGE_S,
                global_costmap_max_age_sim_s=MAX_GLOBAL_COST_AGE_S, own_map_max_age_sim_s=MAX_OWN_MAP_AGE_S))


def install():
    original = shared_navigation_map.install_hq

    def with_seed_recovery(node, revision):
        install_before_shared_navigation(node)
        return original(node, revision)

    shared_navigation_map.install_hq = with_seed_recovery
