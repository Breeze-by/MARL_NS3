"""Pure H1.1 admission for immutable F0 / ObservedGainRate decisions.

Pass the same observation and complete routes returned by observe_routes().
The returned WAIT is a dispatch disposition, never an edited JointAction.
Even a clear F0 route supplies no permission for a replanning NavigateToPose.
"""

from dataclasses import dataclass
from itertools import pairwise
import math
from numbers import Real

from multi_robot_exploration.allocation import KEEP, WAIT
from multi_robot_exploration.joint import choice_to_slot, slot_mask

from .resource_leasing import FRAME, MAX_POSE_AGE_S, RADIUS_M, ROBOTS, swept_path_touches


# Room6101 SW/W doorway, from wall_012 and wall_013 in s04r07's effective SDF.
RESOURCE = 'H1.1'
BOUNDS = (-4.123783647365, -1.81354729888, -2.723783647365, -1.66354729888)
CENTER = (-3.423783647365, -1.73854729888)
PARK_OFFSET_M = .80
# The doorway has 0.70 m clearance from its centerline to either wall.
# Reserve room for the observed stopping displacement as well as path error.
TRACKING_TUBE_M = .16
GOAL_TOLERANCE_M = .25
MAX_APPROACH_M = 1.50
MAX_CROSSING_M = 1.90
CLEARANCE_M = RADIUS_M + TRACKING_TUBE_M
_LEASE_UNKNOWN = object()


@dataclass(frozen=True)
class Intent:
    robot: str
    decision_id: int
    map_version: int
    observed_g: float
    observed_token: int
    choice: int
    target: tuple | None
    route: tuple | None
    route_class: str
    direction: int = 0  # +1 south to north, -1 north to south


@dataclass(frozen=True)
class Ownership:
    """One original frontier reservation selected for staging by the caller."""

    intent: Intent
    token: int


@dataclass(frozen=True)
class DoorLease:
    owner: Ownership
    lease_id: str


@dataclass(frozen=True)
class Parked:
    """Caller verified standstill and closure of any preceding owned motion."""

    owner: Ownership
    stamp_g: float


@dataclass(frozen=True)
class ClearedDoor:
    """Caller witnessed the closed crossing UUID and a clear, released lease."""

    lease: DoorLease
    stamp_g: float


@dataclass(frozen=True)
class Segment:
    owner: Ownership
    phase: str
    waypoints: tuple  # XY yaw, including the actual start
    pose_g: float
    checked_g: float
    lease: DoorLease | None = None
    resource: str = RESOURCE
    frame: str = FRAME
    tube_radius_m: float = TRACKING_TUBE_M
    goal_tolerance_m: float = GOAL_TOLERANCE_M


@dataclass(frozen=True)
class Admission:
    disposition: str
    reason: str | None = None
    segment: Segment | None = None


def _finite(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _current_poses(poses, now_g, observed_g):
    return (poses is not None and poses.keys() == set(ROBOTS) and _finite(now_g) and now_g >= observed_g
            and all(p is not None and len(p) == 4 and all(map(_finite, p))
                    and 0 <= now_g - p[3] <= MAX_POSE_AGE_S for p in poses.values()))


def _xy(point):
    if point is not None and len(point) >= 2 and all(map(_finite, point[:2])):
        return tuple(map(float, point[:2]))
    return None


def _side(y, clearance):
    return int(y > BOUNDS[3] + clearance) - int(y < BOUNDS[1] - clearance)


def _in_box(box, point):
    return all(box[i] <= point[i] <= box[i + 2] for i in (0, 1))


def _x_at_y(a, b, y):
    return a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])


def _classify(route):
    if not route:
        return 'unknown', 0
    tube_box = tuple(edge + (-1 if i < 2 else 1) * TRACKING_TUBE_M for i, edge in enumerate(BOUNDS))
    parts = tuple(pairwise(route))
    hits = [i for i, edge in enumerate(parts) if swept_path_touches(tube_box, edge)]
    if not hits:
        return 'clear', 0
    start, finish = _side(route[0][1], CLEARANCE_M), _side(route[-1][1], CLEARANCE_M)
    if not start or finish != -start:
        return 'touches', 0
    first, last = hits[0], hits[-1]
    # A single passage through the padded south/north faces, without an excursion
    # out of the box or a reversal inside it. Touching any other way is ambiguous.
    box = tuple(edge + (-1 if i < 2 else 1) * CLEARANCE_M for i, edge in enumerate(BOUNDS))
    entry, exit_y = (box[1], box[3]) if finish == 1 else (box[3], box[1])
    if (not all(_in_box(box, p) for p in route[first + 1:last + 1])
            or any(finish * (b[1] - a[1]) < 0 for a, b in parts[first:last + 1])):
        return 'touches', 0
    for (a, b), face in ((parts[first], entry), (parts[last], exit_y)):
        if (a[1] == b[1] or not min(a[1], b[1]) <= face <= max(a[1], b[1])
                or not box[0] <= _x_at_y(a, b, face) <= box[2]):
            return 'touches', 0
    for a, b in parts[first:last + 1]:
        if (a[1] != b[1] and min(a[1], b[1]) <= CENTER[1] <= max(a[1], b[1])
                and BOUNDS[0] < _x_at_y(a, b, CENTER[1]) < BOUNDS[2]):
            return 'crossing', finish
    return 'touches', 0


def capture_intents(observation, action, routes):
    """Bind routes to their exact original candidate index, start and target."""
    robots, candidates = observation['robots'], observation['candidates']
    if ((action.decision_id, action.map_version) != (observation['decision_id'], observation['map_version'])
            or len(action.choices) != len(robots) or len(routes) != len(candidates)):
        raise ValueError('F0 intent and route capture must share one snapshot')
    result = []
    for row, (robot, choice) in enumerate(zip(robots, action.choices, strict=True)):
        if (type(choice) is not int or not WAIT <= choice < len(candidates)
                or not slot_mask(observation, row, action.choices[:row])[choice_to_slot(choice)]):
            raise ValueError('Original action violates the F0 joint mask')
        target = route = None
        if choice >= 0:
            candidate = candidates[choice]
            target = _xy(candidate['position'])
            if candidate['robot'] != robot['id'] or candidate['frame'] != FRAME or target is None:
                raise ValueError('Original candidate requires the selected robot and merge_map target')
            if routes[choice] is not None:
                points = tuple(_xy(p) for p in routes[choice])
                if (len(points) >= 2 and None not in points and points[0] == _xy(robot['pose'])
                        and points[-1] == target):
                    route = points
        route_class, direction = _classify(route)
        result.append(Intent(robot['id'], action.decision_id, action.map_version, observation['sim_stamp'],
                             robot['task_token'], choice, target, route, route_class, direction))
    return tuple(result)


def admit(intent, *, owner=None, now_g=None, poses=None, prior_motion_fenced=False,
          parked=None, lease=_LEASE_UNKNOWN, certify=None, one_bend=False):
    """Return a bounded segment only after an affirmative exact-path check.

    The caller serializes one H1.1 staging owner across both pockets and
    supplies the authoritative current lease (None means known unleased).
    The token is the original reservation's token, shared by all child
    segments. The caller fences prior UUIDs and recovery writers and keeps any
    other motion out of the reserved corridor and pockets. Poses are a complete
    reconciled merge_map snapshot of (x, y, yaw, source_stamp_g).
    `certify(segment)` must return True for those exact stamped waypoints and
    tube using the actual fresh map, costmap and TF checks, including peers,
    controller start and the goal-tolerance envelope. Missing/unknown data
    must fail it. Recheck at execution. The caller retains the lease until the
    child action is closed and sustained fresh body clearance is confirmed.
    This function sends nothing and does not declare the frontier completed.
    """
    if intent.choice in (KEEP, WAIT):
        return Admission('KEEP' if intent.choice == KEEP else 'WAIT', 'original_action')
    if intent.route_class != 'crossing':
        return Admission('WAIT', {'unknown': 'local_route_unavailable', 'clear': 'outside_motion_unverified',
                                  'touches': 'ambiguous_resource_passage'}[intent.route_class])
    if owner is None or owner.intent != intent or type(owner.token) is not int or owner.token != intent.observed_token + 1:
        return Admission('WAIT', 'original_frontier_ownership_missing')
    if prior_motion_fenced is not True:
        return Admission('WAIT', 'prior_motion_unresolved')
    if lease is _LEASE_UNKNOWN:
        return Admission('WAIT', 'resource_lease_unknown')
    if not _current_poses(poses, now_g, intent.observed_g):
        return Admission('WAIT', 'current_common_poses_unavailable')

    heading = intent.direction * math.pi / 2
    entry = (CENTER[0], CENTER[1] - intent.direction * PARK_OFFSET_M, heading)
    exit_pose = (CENTER[0], CENTER[1] + intent.direction * PARK_OFFSET_M, heading)
    own_pose = poses[intent.robot]
    start = tuple(map(float, own_pose[:3]))
    if _side(start[1], CLEARANCE_M) != -intent.direction:
        return Admission('WAIT', 'start_outside_clear_approach_side')
    if lease is not None and (lease.owner != owner or not lease.lease_id):
        return Admission('WAIT', 'resource_held_by_other_owner')
    if intent.direction * (intent.target[1] - exit_pose[1]) < 0:
        return Admission('WAIT', 'frontier_before_certified_exit')
    park_distance = math.dist(start[:2], entry[:2])

    if parked is None:
        if lease is not None or park_distance <= GOAL_TOLERANCE_M:
            return Admission('WAIT', 'park_confirmation_required')
        if park_distance > MAX_APPROACH_M:
            return Admission('WAIT', 'approach_exceeds_segment_budget')
        segment = Segment(owner, 'pre_door', (start, entry), own_pose[3], now_g)
    else:
        if (parked.owner != owner or not _finite(parked.stamp_g)
                or not intent.observed_g <= parked.stamp_g <= own_pose[3]
                or park_distance > GOAL_TOLERANCE_M):
            return Admission('WAIT', 'park_confirmation_mismatch')
        if any(swept_path_touches(BOUNDS, (p[:2], p[:2]))
               for robot, p in poses.items() if robot != intent.robot):
            return Admission('WAIT', 'nonowner_resource_occupancy')
        path = (start, (*CENTER, heading), exit_pose)
        if sum(math.dist(a[:2], b[:2]) for a, b in pairwise(path)) > MAX_CROSSING_M:
            return Admission('WAIT', 'crossing_exceeds_segment_budget')
        segment = Segment(owner, 'crossing', path, own_pose[3], now_g, lease)

    if certify is None or certify(segment) is not True:
        if one_bend and segment.phase == 'pre_door' and certify is not None:
            # Keep the same live start and parking anchor. Try one cell
            # left, then right, of the straight connector's midpoint.
            dx, dy = entry[0] - start[0], entry[1] - start[1]
            for offset in (.05, -.05):
                mid = (start[0] + dx/2 - offset * dy/park_distance,
                       start[1] + dy/2 + offset * dx/park_distance, math.atan2(dy, dx))
                if (_side(mid[1], CLEARANCE_M) != -intent.direction
                        or math.dist(start[:2], mid[:2]) + math.dist(mid[:2], entry[:2]) > MAX_APPROACH_M):
                    continue
                bent = Segment(owner, 'pre_door', (start, mid, entry), own_pose[3], now_g)
                if certify(bent) is True:
                    return Admission('pre_door', segment=bent)
        return Admission('WAIT', 'strict_corridor_unverified')
    if segment.phase == 'crossing' and lease is None:
        return Admission('WAIT', 'lease_required')
    return Admission(segment.phase, segment=segment)


def admit_final(owner, cleared, *, now_g, poses, waypoints, lease=_LEASE_UNKNOWN,
                prior_motion_fenced=False, certify=None):
    """Check a newly computed path from the exit pocket to the original frontier."""
    intent = owner.intent
    if (prior_motion_fenced is not True or lease is not None or cleared is None
            or cleared.lease.owner != owner or not cleared.lease.lease_id):
        return Admission('WAIT', 'closed_crossing_clearance_required')
    if not _current_poses(poses, now_g, intent.observed_g):
        return Admission('WAIT', 'current_common_poses_unavailable')
    start = poses[intent.robot]
    if not intent.observed_g <= cleared.stamp_g <= start[3]:
        return Admission('WAIT', 'exit_clearance_snapshot_mismatch')

    path = tuple(map(tuple, waypoints)) if waypoints else ()
    if (len(path) < 2 or path[0] != tuple(start[:3]) or path[-1][:2] != intent.target
            or not all(len(p) == 3 and all(map(_finite, p)) for p in path)
            or any(a[:2] == b[:2] for a, b in pairwise(path))):
        return Admission('WAIT', 'exact_frontier_path_unavailable')
    # The release is final. The segment may depart the exit pocket but may
    # not return its swept centerline through H1.1 under the released lease.
    box = tuple(edge + (-1 if i < 2 else 1)*TRACKING_TUBE_M for i, edge in enumerate(BOUNDS))
    if (_side(start[1], CLEARANCE_M) != intent.direction
            or _side(path[-1][1], CLEARANCE_M) != intent.direction
            or swept_path_touches(box, path)):
        return Admission('WAIT', 'final_path_would_reenter_door')
    segment = Segment(owner, 'final', path, start[3], now_g)
    if certify is None or certify(segment) is not True:
        return Admission('WAIT', 'strict_corridor_unverified')
    return Admission(segment.phase, segment=segment)
