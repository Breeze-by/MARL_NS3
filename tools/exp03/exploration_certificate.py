"""Exact, source-stamped map certificate for an EXP-03 Rooms segment."""

from dataclasses import dataclass
from itertools import pairwise
import math

from . import follow_path_dispatch as fp
from .exploration_segments import FRAME
from .resource_leasing import MAX_POSE_AGE_S, POSITION_MARGIN_M, RADIUS_M, ROBOTS


@dataclass(frozen=True)
class Certificate:
    common_path: tuple
    local_path: tuple
    source_g: float
    evidence: dict


def certify(node, segment, poses, *, witness=None):
    """Return (certificate, evidence) for the supplied segment, or (None, evidence).

    Run under the HQ lock with the independently freshness-checked common
    pose snapshot. Only pre-door staging can use the S01 costmap witness
    for occupied shared cells under the start. Own SLAM always retains veto.
    The caller still owns motion,
    reservations and timeout; a certificate has no action authority.
    """
    from rclpy.time import Time
    from tf2_ros import TransformException

    robot = segment.owner.intent.robot
    now = node.now()
    path = segment.waypoints
    radius = RADIUS_M + segment.tube_radius_m
    info = dict(robot=robot, phase=segment.phase, checked_g=now, pose_g=segment.pose_g,
                common_path=path, corridor_radius_m=radius, resource=segment.resource)

    def deny(reason, **details):
        return None, dict(info, reason=reason, **details)

    if (poses is None or poses.keys() != set(ROBOTS) or segment.frame != FRAME
            or not 0 <= now - segment.checked_g <= fp.MAX_TRACKING_GAP_S
            or any(pose is None or len(pose) != 4 or not all(map(math.isfinite, pose))
                   or not 0 <= now - pose[3] <= MAX_POSE_AGE_S for pose in poses.values())
            or tuple(poses[robot][:3]) != path[0] or poses[robot][3] != segment.pose_g):
        return deny('stale_or_changed_segment_snapshot')
    native = node.allocator.robots[robot]
    if (native.pose is None or len(native.pose) != 3 or not all(map(math.isfinite, native.pose))
            or not 0 <= now - native.stamp <= MAX_POSE_AGE_S):
        return deny('fresh_native_pose_unavailable')
    delta = math.dist(path[0][:2], native.pose[:2])
    info.update(native_pose_g=native.stamp, pose_delta_m=delta)
    if delta > POSITION_MARGIN_M:
        return deny('pose_sources_disagree')
    for peer, pose in poses.items():
        if peer != robot and any(fp.distance_to_segment(pose[:2], a, b) <= radius + RADIUS_M
                                 for a, b in pairwise(path)):
            return deny('peer_in_segment_corridor', peer=peer, peer_pose=pose)

    shared, own = node.shared_navigation_maps.get(robot), node.local_maps.get(robot)
    if not node.shared_navigation_map_active or shared is None or own is None:
        return deny('shared_navigation_map_not_ready')
    info['map_sources'] = {}
    for name, grid in (('shared_navigation', shared), ('own_slam', own)):
        source = fp.stamp_seconds(grid.header.stamp)
        info['map_sources'][name] = dict(source_g=source, frame=grid.header.frame_id)
        if grid.header.frame_id != 'map' or source <= 0 or not 0 <= now - source <= fp.MAX_MAP_AGE_S:
            return deny('stale_or_mismatched_map', blocking_source=name)
    info['map_sources']['shared_navigation']['topic'] = node.shared_navigation_map_topics[robot]
    stamp = Time(nanoseconds=round(segment.pose_g * fp.base.fixed.NS))
    try:
        local_from_common = fp.source_time_transform(node.tf[robot], 'map', FRAME, stamp)
        local_path = tuple(fp.planar_pose(*point, *local_from_common) for point in path)
        info.update(local_from_common=local_from_common, tf_g=segment.pose_g)
        exempt = None
        if segment.phase == 'pre_door' and witness is not None:
            exempt = witness.start_body_check(robot, now, local_path[0], info)
        for name, grid, known, exclusion in (
            ('shared_navigation', shared, True, exempt), ('own_slam', own, False, None),
        ):
            block = fp.corridor_block(grid, local_path, radius, require_known=known,
                                      exempt_occupied=exclusion)
            if block is not None:
                return deny(block['reason'], blocking_source=name, cell=block.get('cell'), value=block.get('value'))
    except (TransformException, ValueError) as exc:
        return deny('map_or_exact_tf_unavailable', detail=str(exc))
    return Certificate(path, local_path, segment.pose_g, info), info
