"""Opt-in S01 ROS-direct A0 HQ entry for a sealed crossing via Nav2 FollowPath."""

from dataclasses import dataclass
from itertools import pairwise
import json
import math
from numbers import Real
import os
from pathlib import Path
import sys
from uuid import uuid4

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp03 import resource_bootstrap as base
from tools.exp03.resource_leasing import Profile as LeaseProfile


VERSION = 'exp03-follow-path-v1'
START_BODY_VERSION = 'exp03-follow-path-start-body-v1'
ACTION = 'follow_path'
FRAME = base.FRAME
GOAL_TOLERANCE_M = .25  # Frozen S01 SimpleGoalChecker.
MAX_MAP_AGE_S = 2.0
MAX_CENTERLINE_M = 4.0
PATH_STEP_M = .05
MAX_TRACKING_GAP_S = .50
MAX_START_COSTMAP_AGE_S = 1.0
START_BODY_RADIUS_M = .25  # Frozen S01 Nav2 robot_radius.
MAX_COSTMAP_POSE_DELTA_M = .02
START_BODY_MAX_COST = 55
REHEADING_MAX_SHIFT_M = .08
REHEADING_MAX_CONNECTOR_ERROR_RAD = .30
START_COSTMAP_FRAMES = {'local': 'odom', 'global': 'map'}
REQUEST = 'rl_actual_nav2_goal_request'
RESPONSE = 'rl_actual_nav2_goal_response'
RESULT = 'rl_actual_nav2_goal_result'
EVENTS = {REQUEST, RESPONSE, RESULT}
DEDICATED = {kind: 'exp03_follow_path_goal_' + kind.rsplit('_', 1)[-1] for kind in EVENTS}


@dataclass(frozen=True)
class Segment:
    waypoints: tuple
    tube_radius_m: float
    axis: int


@dataclass(frozen=True)
class Profile:
    leasing: LeaseProfile
    regions: dict
    segments: dict
    start_body_exclusion: bool
    staging_yaws: dict
    measured_exit_goal: str | None
    reheading_goal: str | None
    parking_goal: str | None


@dataclass
class Tracking:
    path: tuple
    a0_response: bool = False
    armed: bool = False
    stale_since: float | None = None
    sequence: int | None = None
    last_pose_g: float | None = None


def load_profile(workorder):
    """Validate the sealed S01 workorder without ROS or runtime state."""
    leasing = base.load_profile(workorder)
    regions = base.region.load_regions(workorder)
    config = workorder.get('follow_path')
    optional = {'start_body_exclusion', 'staging_yaws', 'measured_exit_goal', 'reheading_goal', 'parking_goal'}
    if (not isinstance(config, dict)
            or set(config) - optional != {'version', 'frame', 'segments'}
            or config['version'] != VERSION or config['frame'] != FRAME
            or not isinstance(config['segments'], dict)):
        raise ValueError(f'Expected explicit {VERSION} segments in {FRAME}')
    start_body = 'start_body_exclusion' in config
    if start_body and config['start_body_exclusion'] != START_BODY_VERSION:
        raise ValueError(f'Unknown FollowPath start-body contract; expected {START_BODY_VERSION}')
    goals = {row.get('goal_id', str(index)): row for index, row in enumerate(workorder['goals'], 1)}
    crossing = config['segments']
    resource = leasing.resources.get('intersection')
    if set(leasing.resources) != {'intersection'} or resource.bounds != (-.30, -.30, .30, .30):
        raise ValueError('FollowPath requires the fixed S01 intersection')
    measured_exit_goal = config.get('measured_exit_goal')
    if 'measured_exit_goal' in config and measured_exit_goal != resource.chains[0][0]:
        raise ValueError('A measured exit can only be tested on the first leased S01 crossing')
    expected = set(crossing)
    parking = config.get('parking_goal')
    if 'parking_goal' in config:
        if (not isinstance(parking, str) or parking not in goals.keys() - crossing.keys()
                or measured_exit_goal is None or measured_exit_goal not in crossing
                or [len(chain) for chain in resource.chains] != [2, 1]
                or resource.chains[0][1] != parking or goals[parking]['release_g'] != 75 or parking in regions):
            raise ValueError('Parking requires a G75 exact second goal in the first measured-exit lease')
        initial = goals[measured_exit_goal]
        axis, side = ('x', 'y') if initial['robot'] == 'tb1' else ('y', 'x')
        if goals[parking][side] != initial[side] or not .30 <= goals[parking][axis] - initial[axis] <= .60:
            raise ValueError('Parking must advance along the measured-exit lane')
        expected.add(parking)
    elif len(resource.chains) != 2 or any(len(chain) != 1 for chain in resource.chains):
        raise ValueError('S01 leases require one crossing per robot')
    reheading = config.get('reheading_goal')
    staging = goals.keys() - expected
    if 'reheading_goal' in config:
        if (not isinstance(reheading, str) or reheading not in staging or goals[reheading]['release_g'] != 40
                or goals[reheading]['robot'] != goals[resource.chains[0][0]]['robot']):
            raise ValueError('Optional S01 reheading must be a G40 goal for the first crosser')
        staging -= {reheading}
    if (expected != set(leasing.by_goal) or len(crossing) != 2
            or {goals[key]['robot'] for key in crossing} != {'tb1', 'tb2'}
            or any(goals[key]['release_g'] != 55 for key in crossing)
            or len(staging) != 3 or {goals[key]['robot'] for key in staging} != set(base.ROBOTS)
            or any(goals[key]['release_g'] != 25 for key in staging)):
        raise ValueError('FollowPath requires the two enrolled S01 G55 crossings and three G25 staging goals')
    staging_yaws = config.get('staging_yaws', {})
    if (not isinstance(staging_yaws, dict) or not staging_yaws.keys() <= goals.keys() - expected
            or not all(base.finite(yaw) and -math.pi <= yaw <= math.pi for yaw in staging_yaws.values())):
        raise ValueError('FollowPath staging yaws must target staging goals and use radians in [-pi, pi]')
    if reheading is not None and reheading not in staging_yaws:
        raise ValueError('S01 reheading requires a sealed staging yaw')
    segments = {}
    for key, row in crossing.items():
        if key in regions or not isinstance(row, dict) or set(row) != {'waypoints', 'tube_radius_m'}:
            raise ValueError(f'FollowPath goal {key} must have an exact endpoint and a sealed segment')
        poses, tube = row['waypoints'], row['tube_radius_m']
        if (not isinstance(poses, (list, tuple)) or not 2 <= len(poses) <= 16
                or not all(isinstance(p, (list, tuple)) and len(p) == 3 and all(map(base.finite, p))
                           for p in poses)
                or not base.finite(tube) or not 0 < tube <= .12):
            raise ValueError(f'FollowPath goal {key} needs finite [x,y,yaw] waypoints and a tracking tube <=0.12 m')
        xy = [tuple(p[:2]) for p in poses]
        lengths = [math.dist(a, b) for a, b in pairwise(xy)]
        goal = goals[key]
        axis = 0 if goal['robot'] == 'tb1' else 1
        box = resource.bounds
        # A short test exit removes only the static tolerance allowance.
        # The runtime always waits for actual footprint clearance after the terminal.
        nominal_margin = 0. if key == measured_exit_goal else GOAL_TOLERANCE_M
        if (xy[-1] != (goal['x'], goal['y']) or poses[-1][2] != goal.get('yaw', 0.)
                or not any(base.region.contains(box, p) for p in xy[:-1])
                or xy[-1][axis] - box[axis + 2] <= base.RADIUS_M + tube + nominal_margin
                or min(lengths) == 0 or sum(lengths) >= MAX_CENTERLINE_M):
            raise ValueError(f'FollowPath goal {key} needs the exact clear exit and a bounded route via the intersection')
        segments[key] = Segment(tuple(map(tuple, poses)), tube, axis)
    return Profile(leasing, regions, segments, start_body, staging_yaws, measured_exit_goal, reheading, parking)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / base.fixed.NS


def planar_yaw(q):
    if not (abs(q.x) <= 1e-6 and abs(q.y) <= 1e-6
            and math.isclose(q.z * q.z + q.w * q.w, 1., abs_tol=1e-6)):
        raise ValueError('expected a normalized planar quaternion')
    return 2 * math.atan2(q.z, q.w)


def planar_pose(x, y, yaw, origin_x, origin_y, rotation):
    c, s = math.cos(rotation), math.sin(rotation)
    return origin_x + c*x - s*y, origin_y + s*x + c*y, yaw + rotation


def source_time_transform(buffer, target, source, stamp):
    tf = buffer.lookup_transform(target, source, stamp)
    transform = tf.transform
    point = transform.translation
    if (tf.header.frame_id != target or tf.child_frame_id != source
            or (tf.header.stamp.sec * base.fixed.NS + tf.header.stamp.nanosec) != stamp.nanoseconds
            or not all(map(math.isfinite, (point.x, point.y, point.z)))):
        raise ValueError('mismatched source-time costmap transform')
    return point.x, point.y, planar_yaw(transform.rotation)


def distance_to_segment(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    t = ((point[0]-start[0])*dx + (point[1]-start[1])*dy) / (dx*dx + dy*dy)
    t = min(1., max(0., t))
    return math.hypot(point[0]-start[0]-t*dx, point[1]-start[1]-t*dy)


def corridor_block(grid, path, radius, *, require_known, exempt_occupied=None):
    """Return a blocking cell. A half-cell diagonal covers the whole raster cell."""
    origin = grid.info.origin
    ox, oy = origin.position.x, origin.position.y
    yaw = planar_yaw(origin.orientation)
    resolution = grid.info.resolution
    width, height = grid.info.width, grid.info.height
    if not (all(map(base.finite, (ox, oy, resolution))) and resolution > 0
            and len(grid.data) == width * height and width and height):
        raise ValueError('invalid occupancy grid geometry')
    points = [planar_pose(x-ox, y-oy, 0., 0., 0., -yaw)[:2] for x, y, _ in path]
    cell_radius = radius + resolution / math.sqrt(2.)
    for a, b in pairwise(points):
        xlo, xhi = sorted((a[0], b[0]))
        ylo, yhi = sorted((a[1], b[1]))
        left, right = math.floor((xlo-radius)/resolution), math.floor((xhi+radius)/resolution)
        bottom, top = math.floor((ylo-radius)/resolution), math.floor((yhi+radius)/resolution)
        if require_known and (min(left, bottom) < 0 or right >= width or top >= height):
            return dict(reason='corridor_outside_grid')
        for row in range(max(0, bottom), min(top + 1, height)):
            for col in range(max(0, left), min(right + 1, width)):
                value = grid.data[row*width + col]
                if (value == 0 or (not require_known and value < 0)
                        or distance_to_segment(((col+.5)*resolution, (row+.5)*resolution), a, b) > cell_radius):
                    continue
                if value == 100 and exempt_occupied is not None and exempt_occupied(grid, col, row):
                    continue
                return dict(reason='corridor_cell_not_free', cell=[col, row], value=value)
    return None


def cell_corners(grid, col, row):
    origin = grid.info.origin
    yaw = planar_yaw(origin.orientation)
    res = grid.info.resolution
    return [planar_pose(c*res, r*res, 0., origin.position.x, origin.position.y, yaw)[:2]
            for c, r in ((col, row), (col+1, row), (col+1, row+1), (col, row+1))]


def covered_costs(corners, grid, cost_from_map):
    """Sample every costmap cell with positive-area overlap with a source cell."""
    origin = grid.info.origin
    yaw = planar_yaw(origin.orientation)
    res, width, height = grid.info.resolution, grid.info.width, grid.info.height
    if (not math.isfinite(res) or res <= 0 or not width or not height
            or len(grid.data) != width*height
            or not all(map(math.isfinite, (origin.position.x, origin.position.y)))):
        raise ValueError('invalid costmap geometry')
    poly = []
    for x, y in corners:
        cx, cy, _ = planar_pose(x, y, 0., *cost_from_map)
        u, v, _ = planar_pose(cx-origin.position.x, cy-origin.position.y, 0., 0., 0., -yaw)
        poly.append((u/res, v/res))
    xs, ys = zip(*poly)
    eps = 1e-9
    left, right = math.floor(min(xs)+eps), math.ceil(max(xs)-eps)
    bottom, top = math.floor(min(ys)+eps), math.ceil(max(ys)-eps)
    if min(left, bottom) < 0 or right > width or top > height:
        return None
    a, b, c, _ = poly
    # The bounding indices checked both costmap axes. Check the source
    # rectangle normals too, so a rotated cell does not borrow adjacent costs.
    axes = ((a[1]-b[1], b[0]-a[0]), (b[1]-c[1], c[0]-b[0]))
    limits = [tuple(sorted(u*x+v*y for x, y in poly)[::3]) for u, v in axes]
    cells = []
    for row in range(bottom, top):
        for col in range(left, right):
            for (u, v), (lo, hi) in zip(axes, limits):
                center = (col+.5)*u + (row+.5)*v
                extent = (abs(u)+abs(v))/2
                if center+extent <= lo+eps or center-extent >= hi-eps:
                    break
            else:
                cells.append([col, row, grid.data[row*width+col]])
    return cells or None


def make_goal(path, stamp):
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import FollowPath

    goal = FollowPath.Goal()
    goal.controller_id = 'FollowPath'
    goal.goal_checker_id = 'goal_checker'
    goal.path.header.frame_id = 'map'
    goal.path.header.stamp = stamp

    def append(x, y, yaw):
        pose = PoseStamped()
        pose.header = goal.path.header
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.)
        pose.pose.orientation.w = math.cos(yaw / 2.)
        goal.path.poses.append(pose)

    append(*path[0])
    for a, b in pairwise(path):
        steps = math.ceil(math.dist(a[:2], b[:2]) / PATH_STEP_M)
        turn = math.remainder(b[2] - a[2], math.tau)
        for step in range(1, steps):
            f = step / steps
            append(a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]), a[2]+f*turn)
        append(*b)
    return goal


class EndpointSafety:
    """Use the original A0 hook, with an endpoint-aware client for FollowPath only."""

    def __init__(self, original, follow_path):
        self.original = original
        self.follow_path = follow_path

    def call(self, row, kind):
        if row.get('action') != ACTION:
            return self.original.call(row, kind)
        ack = self.follow_path.call(row, kind)
        positive = 'registered' if kind == 'request' else 'event_observed'
        if ack.get('action') != ACTION or (ack.get('ok') is True and ack.get(positive) is not True):
            raise ValueError('A0 FollowPath ACK endpoint or disposition mismatch')
        return ack


class StartBodyWitness:
    """Source-timed Nav2 costmaps for checking occupied shared-grid cells under the robot."""

    def __init__(self, node, robots):
        self.node = node
        self.start_costmap_topics = {}
        self.start_costmap_samples = {}
        if robots:
            from nav_msgs.msg import OccupancyGrid
            from rclpy.qos import DurabilityPolicy, QoSProfile

            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for robot in robots:
                for layer in START_COSTMAP_FRAMES:
                    key = (robot, layer)
                    topic = f'/{robot}/{layer}_costmap/costmap'
                    self.start_costmap_topics[key] = topic
                    node.subscriptions_kept.append(node.create_subscription(
                        OccupancyGrid, topic, lambda grid, k=key: self.receive_start_costmap(k, grid), qos))

    def start_body_check(self, robot, now, start, provenance):
        body = dict(version=START_BODY_VERSION, start_xy=start[:2],
                    radius_m=START_BODY_RADIUS_M, max_costmap_age_s=MAX_START_COSTMAP_AGE_S,
                    max_xy_delta_m=MAX_COSTMAP_POSE_DELTA_M, max_cost=START_BODY_MAX_COST,
                    excluded_cells=[], costmaps={})
        provenance['start_body_exclusion'] = body
        return self.start_body_exemption(robot, now, start, body)

    def receive_start_costmap(self, key, grid):
        received = self.node.now()
        with self.node.lock:
            self.start_costmap_samples[key] = (grid, received)

    def start_costmap_witnesses(self, robot, now, start, evidence):
        from rclpy.time import Time
        from tf2_ros import TransformException

        buffer = self.node.tf[robot]
        witnesses = {}
        for layer, frame in START_COSTMAP_FRAMES.items():
            key = (robot, layer)
            sample = self.start_costmap_samples.get(key)
            facts = evidence[layer] = dict(topic=self.start_costmap_topics[key], expected_frame=frame)
            if sample is None:
                facts['reason'] = 'costmap_missing'
                return None
            grid, received = sample
            source = stamp_seconds(grid.header.stamp)
            facts.update(frame=grid.header.frame_id, source_g=source, received_g=received,
                         source_age_s=now-source, receipt_age_s=now-received)
            if (grid.header.frame_id != frame or source <= 0
                    or not all(0 <= now-g <= MAX_START_COSTMAP_AGE_S for g in (source, received))):
                facts['reason'] = 'costmap_stale_future_or_wrong_frame'
                return None
            stamp = Time.from_msg(grid.header.stamp)
            try:
                projection = (source_time_transform(buffer, frame, 'map', stamp)
                              if frame != 'map' else (0., 0., 0.))
                body_xy = source_time_transform(buffer, frame, 'base_link', stamp)[:2]
            except (TransformException, ValueError) as exc:
                facts.update(reason='costmap_source_time_tf_unavailable_or_invalid', detail=str(exc))
                return None
            projected_start = planar_pose(*start, *projection)[:2]
            delta = math.dist(projected_start, body_xy)
            facts.update(tf_g=source, costmap_from_map=projection, body_xy=body_xy,
                         projected_live_start_xy=projected_start, xy_delta_m=delta)
            if delta > MAX_COSTMAP_POSE_DELTA_M:
                facts['reason'] = 'costmap_body_disagrees_with_live_start'
                return None
            witnesses[layer] = grid, projection, body_xy
        return witnesses

    def start_body_exemption(self, robot, now, start, evidence):
        witnesses = None
        excluded = set()

        def may_exempt(grid, col, row):
            nonlocal witnesses
            key = (col, row)
            if key in excluded:
                return True
            corners = cell_corners(grid, col, row)
            if max(math.dist(point, start[:2]) for point in corners) > START_BODY_RADIUS_M:
                return False
            if witnesses is None:
                witnesses = self.start_costmap_witnesses(robot, now, start, evidence['costmaps'])
                if witnesses is None:
                    return False
            facts = dict(cell=[col, row], costmap_cells={})
            for layer, (costmap, projection, body_xy) in witnesses.items():
                projected = [planar_pose(*point, 0., *projection)[:2] for point in corners]
                if max(math.dist(point, body_xy) for point in projected) > START_BODY_RADIUS_M:
                    facts.update(reason='cell_outside_costmap_source_body', layer=layer)
                    break
                try:
                    costs = covered_costs(corners, costmap, projection)
                except ValueError as exc:
                    facts.update(reason='invalid_costmap_geometry', layer=layer, detail=str(exc))
                    break
                facts['costmap_cells'][layer] = costs
                if not costs or any(not 0 <= value <= START_BODY_MAX_COST for _, _, value in costs):
                    facts.update(reason='costmap_cell_not_known_low_cost', layer=layer)
                    break
            else:
                evidence['excluded_cells'].append(facts)
                excluded.add(key)
                return True
            evidence['blocked_start_cell'] = facts
            return False

        return may_exempt


class FollowPathDispatch(base.ResourceDispatch, StartBodyWitness):
    def __init__(self, node, startup, goals, record, profile):
        from nav2_msgs.action import FollowPath
        from rclpy.action import ActionClient

        self.segments = profile.segments
        self.tracking = {}
        super().__init__(node, startup, goals, record, profile.regions, profile.leasing)
        self.clients = {goal.robot: ActionClient(node, FollowPath, f'/{goal.robot}/{ACTION}')
                        for goal in goals if goal.goal_id in self.segments}
        self.original_send = startup.original_send_goal
        startup.original_send_goal = self.send_goal
        self.original_result = node.goal_result_callback
        node.goal_result_callback = self.goal_result
        self.staging_yaws = profile.staging_yaws
        self.reheading_goal = self.goals.get(profile.reheading_goal)
        self.parking_goal = self.goals.get(profile.parking_goal)
        for robot in {self.goals[key].robot for key in self.staging_yaws}:
            client = node.robot_nav_clients[robot]
            client.send_goal_async = self.stage_sender(robot, client.send_goal_async)
        StartBodyWitness.__init__(self, node, self.clients if profile.start_body_exclusion else ())
        self.record('exp03_follow_path_profile', version=VERSION, source_frame=FRAME, action_frame='map',
                    goals={key: dict(waypoints=segment.waypoints, tube_radius_m=segment.tube_radius_m)
                           for key, segment in self.segments.items()},
                    max_map_age_sim_s=MAX_MAP_AGE_S, max_pose_age_sim_s=base.MAX_POSE_AGE_S,
                    body_radius_m=base.RADIUS_M, path_step_m=PATH_STEP_M,
                    max_tracking_gap_sim_s=MAX_TRACKING_GAP_S,
                    staging_yaws=self.staging_yaws,
                    measured_exit_goal=profile.measured_exit_goal,
                    reheading_goal=profile.reheading_goal,
                    parking_goal=profile.parking_goal,
                    start_body_exclusion=START_BODY_VERSION if profile.start_body_exclusion else None)

    def stage_sender(self, robot, original):
        def send(goal, *args, **kwargs):
            token = self.node.allocator.robots[robot].token
            attempt = self.actions.get((robot, token))
            if attempt is not None and attempt.goal.goal_id in self.staging_yaws:
                yaw = self.staging_yaws[attempt.goal.goal_id]
                orientation = goal.pose.pose.orientation
                # The original goal holds map-from-merge_map rotation. Select
                # the parking heading before the native client logs or sends it.
                heading = planar_yaw(orientation) + yaw
                orientation.z = math.sin(heading / 2)
                orientation.w = math.cos(heading / 2)
                self.record('exp03_follow_path_staging_yaw', robot=robot, token=token,
                            goal_id=attempt.goal.goal_id, common_yaw_rad=yaw, local_yaw_rad=heading)
            return original(goal, *args, **kwargs)
        return send

    def live_path(self, goal, state):
        from rclpy.time import Time
        from tf2_ros import TransformException

        node = self.node
        robot = goal.robot
        segment = self.segments[goal.goal_id]
        native = node.allocator.robots[robot]
        now = node.now()
        if state is None or native.pose is None or not 0 <= now - native.stamp <= base.MAX_POSE_AGE_S:
            return None, dict(reason='fresh_live_pose_unavailable', native_pose_g=native.stamp)
        measured = tuple(native.pose)
        # Humble tf2_geometry_msgs returns numpy.float64 point coordinates.
        # Normalize the live ROS values here; the sealed JSON stays strict.
        valid = [isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)
                 for value in measured]
        values = [float(value) if ok else repr(value) for value, ok in zip(measured, valid)]
        peer_xy = state['poses'][robot]
        reconciliation = dict(native_pose=values,
                              native_types=[f'{type(value).__module__}.{type(value).__qualname__}'
                                            for value in measured],
                              native_pose_g=native.stamp, native_pose_age_s=now-native.stamp,
                              producer_xy=peer_xy, producer_odom_g=state['odom_stamps'][robot],
                              producer_correction_g=state['correction_stamps'][robot],
                              producer_generated_g=state['generated_sim'], producer_sequence=state['sequence'],
                              max_xy_delta_m=base.POSITION_MARGIN_M)
        if len(measured) != 3:
            return None, dict(reason='live_pose_invalid_arity', live_pose=reconciliation)
        if not all(valid):
            return None, dict(reason='live_pose_nonfinite_or_nonnumeric', live_pose=reconciliation)
        start = tuple(values)
        delta = math.dist(start[:2], peer_xy)
        reconciliation.update(xy_delta=[start[0]-peer_xy[0], start[1]-peer_xy[1]], xy_delta_m=delta)
        if delta > base.POSITION_MARGIN_M:
            return None, dict(reason='live_pose_disagrees_with_common_pose', live_pose=reconciliation)
        box = self.profile.resources['intersection'].bounds
        clearance = base.RADIUS_M + segment.tube_radius_m
        if start[segment.axis] >= box[segment.axis] - clearance:
            return None, dict(reason='live_start_outside_clear_approach', start=start, live_pose=reconciliation)

        common_path = (start, *segment.waypoints)
        parts = tuple(pairwise(common_path))
        lengths = [math.dist(a[:2], b[:2]) for a, b in parts]
        if min(lengths) == 0 or sum(lengths) > MAX_CENTERLINE_M:
            return None, dict(reason='live_connector_outside_bounded_path', start=start, live_pose=reconciliation)
        if self.reheading_goal is not None and robot == self.reheading_goal.robot:
            stage = next((attempt for attempt in self.actions.values() if attempt.goal == self.reheading_goal), None)
            if stage is None or not stage.lifecycle_closed or stage.raw_status != 4:
                return None, dict(reason='successful_reheading_not_witnessed', live_pose=reconciliation)
            first = common_path[1]
            bearing = math.atan2(first[1]-start[1], first[0]-start[0])
            error = abs(math.remainder(start[2]-bearing, math.tau))
            reconciliation.update(connector_heading_error_rad=error, connector_bearing_rad=bearing)
            if error > REHEADING_MAX_CONNECTOR_ERROR_RAD:
                return None, dict(reason='live_heading_not_aligned_with_connector', live_pose=reconciliation)
        for peer, xy in state['poses'].items():
            if peer != robot and any(distance_to_segment(xy, a, b) <= clearance+base.RADIUS_M
                                     for a, b in parts):
                return None, dict(reason='peer_in_crossing_corridor', peer=peer, peer_xy=xy,
                                  live_pose=reconciliation)

        own = node.local_maps.get(robot)
        shared = node.shared_navigation_maps.get(robot)
        if not node.shared_navigation_map_active or shared is None or own is None:
            return None, dict(reason='shared_navigation_map_not_ready', live_pose=reconciliation)
        map_g, own_g = stamp_seconds(shared.header.stamp), stamp_seconds(own.header.stamp)
        provenance = dict(map_topic=node.shared_navigation_map_topics[robot], map_g=map_g,
                          own_map_g=own_g, pose_g=native.stamp, peer_sequence=state['sequence'],
                          common_path=common_path, corridor_radius_m=clearance, live_pose=reconciliation)
        if (shared.header.frame_id != 'map' or own.header.frame_id != 'map'
                or not all(0 <= now - g <= MAX_MAP_AGE_S and g > 0 for g in (map_g, own_g))):
            return None, dict(reason='stale_or_mismatched_map', **provenance)
        try:
            tf = node.tf[robot].lookup_transform(
                'map', FRAME, Time(nanoseconds=round(native.stamp * base.fixed.NS)))
        except TransformException:
            return None, dict(reason='fresh_exact_pose_frame_transform_unavailable', **provenance)
        tf_g = stamp_seconds(tf.header.stamp)
        shift = tf.transform.translation
        if (tf.header.frame_id != 'map' or tf.child_frame_id != FRAME
                or abs(tf_g - native.stamp) > 1e-9
                or not all(map(base.finite, (shift.x, shift.y, shift.z))) or abs(shift.z) > 1e-6):
            return None, dict(reason='stale_or_mismatched_frame_transform', tf_g=tf_g, **provenance)
        try:
            rotation = planar_yaw(tf.transform.rotation)
            local_path = tuple(planar_pose(x, y, yaw, shift.x, shift.y, rotation)
                               for x, y, yaw in common_path)
            exempt = None
            if self.start_costmap_topics:
                exempt = self.start_body_check(robot, now, local_path[0], provenance)
            for name, grid, require_known, exclusion in (
                ('shared_navigation', shared, True, exempt), ('own_slam', own, False, None),
            ):
                block = corridor_block(grid, local_path, clearance, require_known=require_known,
                                       exempt_occupied=exclusion)
                if block is not None:
                    return None, dict(**block, map_source=name, tf_g=tf_g, **provenance)
        except ValueError as exc:
            return None, dict(reason='invalid_planar_map_or_transform', detail=str(exc), **provenance)
        return local_path, dict(tf_g=tf_g, local_from_common=[shift.x, shift.y, rotation], **provenance)

    def eligibility(self, goal, state, planned_g):
        if not super().eligibility(goal, state, planned_g):
            return False
        if goal == self.reheading_goal:
            current = state['poses'][goal.robot]
            if math.dist(current, goal.target) > REHEADING_MAX_SHIFT_M:
                self.waiting_for(goal, planned_g, 'follow_path_reheading_shift_exceeds_limit',
                                 None, current_xy=current, max_shift_m=REHEADING_MAX_SHIFT_M)
                return False
        if goal == self.parking_goal:
            name = 'intersection'
            lease = self.leases[name]
            sample = self.evidence(name, goal.robot, state)
            if lease.action.raw_status != 4 or lease.entry is None or sample['occupied_by']:
                self.waiting_for(goal, planned_g, 'follow_path_parking_waits_for_successful_crossing_and_clearance',
                                 name, lease, sample=sample, prior_raw_status=lease.action.raw_status)
                return False
        if goal.goal_id not in self.segments:
            return True
        name, _, _ = self.profile.by_goal[goal.goal_id]
        if not self.clients[goal.robot].server_is_ready():
            self.waiting_for(goal, planned_g, 'follow_path_server_unavailable', name)
            return False
        path, evidence = self.live_path(goal, state)
        if 'live_pose' in evidence:
            body = ({'start_body_exclusion': evidence['start_body_exclusion']}
                    if 'start_body_exclusion' in evidence else {})
            self.record('exp03_follow_path_live_pose', goal_id=goal.goal_id, robot=goal.robot,
                        planned_g=planned_g, preflight_outcome=evidence.get('reason', 'corridor_approved'),
                        **evidence['live_pose'], **body)
        if path is None:
            reason = evidence.pop('reason')
            self.waiting_for(goal, planned_g, 'follow_path_' + reason, name, **evidence)
            return False
        return True

    def lease_event(self, kind, lease, **fields):
        if kind == 'bind' and lease.action.goal.goal_id in self.segments:
            fields['action'] = f'/{lease.robot}/{ACTION}'
        return super().lease_event(kind, lease, **fields)

    def observe_path(self, action, row):
        # A controller_server request is the exact path evidence for these goals.
        if action.goal.goal_id not in self.segments:
            super().observe_path(action, row)

    def observe(self, row):
        if row['kind'] == 'a0_safety_ack' and row['original_kind'] == RESPONSE:
            key = (row['robot'], row['token'])
            tracking = self.tracking.get(key)
            ack = row['safety_ack']
            if tracking is not None and ack.get('action') == ACTION:
                tracking.a0_response = ack['ok'] is True and ack['event_observed'] is True
        return super().observe(row)

    def monitor(self):
        from action_msgs.msg import GoalStatus

        node = self.node
        with node.lock:
            for lease in tuple(self.leases.values()):
                if self.closed:
                    break
                action = lease.action
                robot = lease.robot
                tracking = self.tracking.get((robot, action.token))
                native = node.allocator.robots[robot]
                handle = node.goal_handles.get(robot)
                if (tracking is None or action.accepted_g is None or action.terminal is not None
                        or native.cancel_requested or native.uuid != action.uuid or handle is None
                        or bytes(handle.goal_id.uuid).hex() != action.uuid):
                    continue
                if not tracking.armed:
                    if not tracking.a0_response or handle.status != GoalStatus.STATUS_EXECUTING:
                        continue
                    tracking.armed = True
                    self.record('exp03_follow_path_tracking_armed', robot=robot, goal_id=action.goal.goal_id,
                                lease_id=lease.lease_id, token=action.token, request_uuid=action.uuid,
                                action_endpoint=f'/{robot}/{ACTION}', endpoint_raw_status=handle.status)
                self.track(lease, tracking)
            super().monitor()

    def track(self, lease, tracking):
        node = self.node
        action = lease.action
        robot = lease.robot
        now = node.now()
        state = self.fresh()
        shared = node.shared_navigation_maps.get(robot)
        own = node.local_maps.get(robot)
        fresh_maps = all(grid is not None and grid.header.frame_id == 'map'
                         and 0 <= now - stamp_seconds(grid.header.stamp) <= MAX_MAP_AGE_S
                         for grid in (shared, own))
        reason = None
        tube = self.segments[action.goal.goal_id].tube_radius_m
        details = dict(tube_radius_m=tube, last_fresh_pose_g=tracking.last_pose_g)
        if state is None or not fresh_maps:
            if tracking.stale_since is None:
                tracking.stale_since = now
            if now - tracking.stale_since >= MAX_TRACKING_GAP_S:
                reason = 'tracking_input_stale'
                details.update(stale_since_g=tracking.stale_since,
                               fresh_common_pose=state is not None, fresh_maps=fresh_maps)
        elif tracking.sequence != state['sequence']:
            tracking.stale_since = None
            tracking.sequence = state['sequence']
            xy = state['poses'][robot]
            tracking.last_pose_g = state['odom_stamps'][robot]
            offset = min(distance_to_segment(xy, a, b) for a, b in pairwise(tracking.path))
            if offset > tube:
                reason = 'tracking_center_outside_tube'
                details.update(xy=xy, center_offset_m=offset, pose_g=tracking.last_pose_g,
                               peer_sequence=tracking.sequence)
        else:
            tracking.stale_since = None
        if reason:
            native = node.allocator.robots[robot]
            native.cancel_requested = True
            native.condition = 'exp03_follow_path_tracking_cancel_required'
            self.record('exp03_follow_path_tracking_cancel_requested', robot=robot, goal_id=action.goal.goal_id,
                        lease_id=lease.lease_id, token=action.token, request_uuid=action.uuid,
                        action_endpoint=f'/{robot}/{ACTION}', reason=reason, **details)
            node.dispatch_requested_cancels()

    def send_goal(self, robot, target, token):
        from unique_identifier_msgs.msg import UUID

        action = self.actions.get((robot, token))
        if action is None or action.goal.goal_id not in self.segments:
            return self.original_send(robot, target, token)
        node = self.node
        with node.lock:
            native = node.allocator.robots[robot]
            if node.allocator.halted or native.cancel_requested or native.token != token or native.state != 'pending':
                return
            lease = action.lease
            if (lease is None or lease.action is not action or lease.robot != robot
                    or self.leases.get(lease.resource) is not lease or target != action.goal.target):
                node.halt('exp03_follow_path_invalid_lease')
                return
            if not self.clients[robot].server_is_ready():
                node.allocator.finish(robot, token, 'server_unavailable')
                return
            path, evidence = self.live_path(action.goal, self.fresh())
            if path is None:
                self.record('exp03_follow_path_denied', robot=robot, goal_id=action.goal.goal_id,
                            token=token, lease_id=lease.lease_id, **evidence)
                node.allocator.finish(robot, token, 'follow_path_corridor_unavailable')
                return

            stamp = node.get_clock().now().to_msg()
            goal = make_goal(path, stamp)
            uuid = uuid4().bytes
            uuid_hex = uuid.hex()
            msg = UUID(uuid=list(uuid))
            node.request_uuids[(robot, token)] = uuid_hex
            end = goal.path.poses[-1].pose
            q = end.orientation
            endpoint = f'/{robot}/{ACTION}'
            request = dict(kind=REQUEST, sim=node.now(), robot=robot, token=token, request_uuid=uuid_hex,
                             action=ACTION, action_endpoint=endpoint, decision_id=node.allocator.decision_id,
                             merge_map_target=target, actual_goal_frame='map', actual_goal_stamp=stamp_seconds(stamp),
                             actual_goal_position=[end.position.x, end.position.y, end.position.z],
                             actual_goal_quaternion=[q.x, q.y, q.z, q.w], goal_id=action.goal.goal_id,
                             lease_id=lease.lease_id, path=path, path_pose_count=len(goal.path.poses),
                             **evidence)
            node.record(request)
            if action.uuid != uuid_hex or not action.safety_registered:
                node.halt('exp03_follow_path_missing_registration_ack')
                return

            self.tracking[(robot, token)] = Tracking(evidence['common_path'])
            node.record(dict(request, kind=DEDICATED[REQUEST], endpoint=ACTION))
            future = self.clients[robot].send_goal_async(goal, goal_uuid=msg)
            path_evidence = dict(plan_g=stamp_seconds(stamp), source=endpoint, source_frame='map',
                                 frame=FRAME, endpoint_error_m=0., points=len(goal.path.poses),
                                 first_xy=evidence['common_path'][0][:2], last_xy=target,
                                 touched_resources=[lease.resource], expected_resource=lease.resource,
                                 expected_resource_touched=True, association='exact_follow_path_request_uuid')
            action.path = path_evidence
            self.lease_event('path', lease, **path_evidence)
            future.add_done_callback(lambda done: self.response(action, done))

    def response(self, action, future):
        node = self.node
        robot, token = action.goal.robot, action.token
        with node.lock:
            handle = future.result()
            accepted_uuid = bytes(handle.goal_id.uuid).hex() if handle.accepted else None
            if handle.accepted and accepted_uuid != action.uuid:
                node.halt('exp03_follow_path_response_uuid_mismatch')
                return
            node.record(dict(kind=RESPONSE, sim=node.now(), robot=robot, token=token,
                             request_uuid=action.uuid, accepted=handle.accepted, accepted_uuid=accepted_uuid))
            if handle.accepted and not self.tracking[(robot, token)].a0_response:
                handle.cancel_goal_async()
                node.halt('exp03_follow_path_response_ack_unconfirmed')
                return
            node.goal_response_callback(robot, token, future)

    def goal_result(self, robot, token, result):
        if (robot, token) in self.tracking and result.status not in (4, 5, 6):
            self.record('exp03_follow_path_nonterminal_result', robot=robot, token=token,
                        request_uuid=self.actions[(robot, token)].uuid, raw_status=result.status)
            self.node.halt('exp03_follow_path_nonterminal_result')
            return
        return self.original_result(robot, token, result)

    def install_record_mirror(self):
        record = self.node.record

        def mirror(row):
            kind = row['kind']
            if kind not in EVENTS:
                return record(row)
            action = self.actions.get((row.get('robot'), row.get('token')))
            if action is None or action.goal.goal_id not in self.segments:
                return record(row)
            row = dict(row, action=ACTION, endpoint=ACTION, action_endpoint=f'/{action.goal.robot}/{ACTION}')
            result = record(row)
            if kind != REQUEST:
                record(dict(row, kind=DEDICATED[kind]))
            return result

        self.node.record = mirror


def main():
    workorder = json.loads(Path(os.environ['EXP02_WORKORDER']).read_text())
    profile = load_profile(workorder)
    if os.environ.get('NET01_DIRECT_REFERENCE') != '1':
        raise ValueError('FollowPath dispatch requires direct A0')
    import a0_runtime
    from tools.exp03.follow_path_guard import FollowPathSafetyClient

    session = int(os.environ['NET01_SESSION_ID'])
    socket_path = Path(os.environ['NET01_A0_SAFETY_SOCKET'])
    original_install = a0_runtime.install_hq_record_hook
    original_dispatch = base.fixed.FixedDispatch

    def make_dispatch(node, startup, goals, record):
        dispatch = FollowPathDispatch(node, startup, goals, record, profile)
        node._exp03_follow_path_dispatch = dispatch
        return dispatch

    def install(node, safety):
        original = original_install(node, EndpointSafety(safety, FollowPathSafetyClient(socket_path, session)))
        node._exp03_follow_path_dispatch.install_record_mirror()
        return original

    a0_runtime.install_hq_record_hook = install
    base.fixed.FixedDispatch = make_dispatch
    try:
        return base.fixed.main()
    finally:
        base.fixed.FixedDispatch = original_dispatch
        a0_runtime.install_hq_record_hook = original_install


if __name__ == '__main__':
    main()
