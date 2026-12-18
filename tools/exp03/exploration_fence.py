"""Standalone command predicate for the Rooms H1.1 doorway and staging pockets."""

from dataclasses import dataclass
from itertools import pairwise
import math
from numbers import Real

from .exploration_segments import (
    BOUNDS, CENTER, GOAL_TOLERANCE_M, PARK_OFFSET_M, RESOURCE, TRACKING_TUBE_M,
    DoorLease, Intent, Ownership, Segment,
)
from .resource_leasing import FRAME, RADIUS_M, ROBOTS, footprint_gap


def _pocket(side):
    x, y = CENTER[0], CENTER[1] + side * PARK_OFFSET_M
    # The box encloses the parking goal checker's center tolerance disk.
    t = GOAL_TOLERANCE_M
    return x - t, y - t, x + t, y + t


SOUTH_POCKET, NORTH_POCKET = _pocket(-1), _pocket(1)
PROTECTED = (BOUNDS, SOUTH_POCKET, NORTH_POCKET)
UNKNOWN_LEASE = object()


@dataclass(frozen=True)
class PlatformBound:
    """Binding to an independently established bound for this exact platform.

    body_radius_m encloses the footprint at every yaw plus localization error.
    stop_travel_m bounds all center travel from the stamped pose through a
    subsequent enforced halt, for the listed speed caps and sample ages. It
    includes sampling, tracking error, command transport, watchdog, actuation,
    and braking, including reversals and turns. The predicate supplies no such
    bound itself. The binding must apply to the active driver and controller.
    """

    binding: str
    body_radius_m: float
    stop_travel_m: float
    max_linear_mps: float
    max_angular_radps: float
    max_sample_age_s: float


@dataclass(frozen=True)
class Pose:
    robot: str
    frame: str
    stamp_g: float
    x: float
    y: float


@dataclass(frozen=True)
class Velocity:
    stamp_g: float
    linear_mps: float
    angular_radps: float


@dataclass(frozen=True)
class Command:
    source: str  # Classified single writer: 'smoother' or 'behavior'.
    velocity: Velocity  # Differential-drive linear.x and angular.z only.
    follow_path_uuid: str | None = None
    nav_uuid: str | None = None


@dataclass(frozen=True)
class FollowPathPermission:
    uuid: str
    segment: Segment
    accepted_g: float
    expires_g: float


def _finite(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _fresh(stamp_g, now_g, max_age):
    return _finite(stamp_g) and 0 <= stamp_g <= now_g and now_g - stamp_g <= max_age


def _bounded(velocity, now_g, bound):
    return (isinstance(velocity, Velocity)
            and _fresh(velocity.stamp_g, now_g, bound.max_sample_age_s)
            and _finite(velocity.linear_mps) and abs(velocity.linear_mps) <= bound.max_linear_mps + 1e-9
            and _finite(velocity.angular_radps) and abs(velocity.angular_radps) <= bound.max_angular_radps + 1e-9)


def _touches(box, xy, radius):
    return footprint_gap(box, xy) <= radius - RADIUS_M + 1e-9


def _segment_distance(xy, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    if dx == dy == 0:
        return math.dist(xy, start[:2])
    fraction = ((xy[0] - start[0]) * dx + (xy[1] - start[1]) * dy) / (dx*dx + dy*dy)
    fraction = min(1, max(0, fraction))
    return math.hypot(xy[0] - start[0] - fraction*dx, xy[1] - start[1] - fraction*dy)


def allows_command(*, robot, now_g, pose, measured, command, bound,
                   current_follow_path_uuid=None, current_owner=None,
                   current_lease=UNKNOWN_LEASE, permission=None, current_nav_uuid=None):
    """Return whether the caller may forward this exact command.

    The caller must serialize the live accepted action UUID, current
    owner/lease and command provenance with this decision. Tag a smoother
    sample only after it is attributable to that accepted action, with no
    prior action or queued command able to write through. A missing lease
    snapshot differs from a verified unleased doorway (None). Use source-time
    ROS pose transformed into merge_map and velocity measured on the same
    robot. Reject unclassified writers and twists using other axes at the
    relay. On denial the relay must inhibit motion via its bound stop path.
    Relay wiring, watchdog timing and stopping evidence are outside this
    predicate.
    """
    if (robot not in ROBOTS or not _finite(now_g) or not isinstance(bound, PlatformBound)
            or not isinstance(bound.binding, str) or not bound.binding.strip()
            or not all(_finite(x) and x > 0 for x in (
                bound.body_radius_m, bound.stop_travel_m, bound.max_linear_mps,
                bound.max_angular_radps, bound.max_sample_age_s))
            or bound.body_radius_m < RADIUS_M
            or not isinstance(pose, Pose) or pose.robot != robot or pose.frame != FRAME
            or not _fresh(pose.stamp_g, now_g, bound.max_sample_age_s)
            or not all(map(_finite, (pose.x, pose.y)))
            or not isinstance(command, Command) or command.source not in ('smoother', 'behavior')
            or not _bounded(measured, now_g, bound) or not _bounded(command.velocity, now_g, bound)):
        return False

    xy = pose.x, pose.y
    radius = bound.body_radius_m + bound.stop_travel_m
    if current_nav_uuid is not None or command.nav_uuid is not None:
        # Only the controller of the sole leased NavigateToPose may enter.
        # Recovery writers keep the ordinary stopping envelope.
        if (not current_nav_uuid or command.nav_uuid != current_nav_uuid
                or current_follow_path_uuid is not None or command.follow_path_uuid is not None
                or permission is not None or not isinstance(current_owner, Ownership)
                or current_owner.intent.robot != robot or not isinstance(current_lease, DoorLease)
                or not current_lease.lease_id or current_lease.owner != current_owner):
            return False
        if command.source == 'smoother':
            return True
    if (current_follow_path_uuid is None and command.follow_path_uuid is None
            and not any(_touches(box, xy, radius) for box in PROTECTED)):
        return True

    if (command.source != 'smoother' or not isinstance(permission, FollowPathPermission)
            or not isinstance(permission.uuid, str) or not permission.uuid
            or permission.uuid != current_follow_path_uuid
            or permission.uuid != command.follow_path_uuid
            or not all(map(_finite, (permission.accepted_g, permission.expires_g)))
            or not 0 <= permission.accepted_g <= command.velocity.stamp_g <= now_g < permission.expires_g):
        return False

    segment = permission.segment
    if (not isinstance(segment, Segment) or segment.frame != FRAME or segment.resource != RESOURCE
            or not isinstance(current_owner, Ownership) or segment.owner != current_owner
            or not isinstance(current_owner.intent, Intent) or current_owner.intent.robot != robot
            or current_owner.intent.direction not in (-1, 1)
            or not _finite(segment.checked_g) or not 0 <= segment.checked_g <= permission.accepted_g
            or not _finite(segment.tube_radius_m) or not 0 < segment.tube_radius_m <= TRACKING_TUBE_M
            or not isinstance(segment.waypoints, tuple) or len(segment.waypoints) < 2
            or not all(isinstance(p, tuple) and len(p) == 3 and all(map(_finite, p))
                       for p in segment.waypoints)):
        return False

    if segment.phase in ('pre_door', 'final'):
        entry_pocket, exit_pocket = ((SOUTH_POCKET, NORTH_POCKET) if current_owner.intent.direction == 1
                                     else (NORTH_POCKET, SOUTH_POCKET))
        forbidden_pocket = exit_pocket if segment.phase == 'pre_door' else entry_pocket
        if (current_lease is not None or segment.lease is not None
                or any(_touches(box, xy, radius) for box in (BOUNDS, forbidden_pocket))):
            return False
    elif (segment.phase != 'crossing' or not isinstance(current_lease, DoorLease)
          or not current_lease.lease_id or current_lease != segment.lease or current_lease.owner != current_owner):
        return False

    # The stopping disk around the live center must fit in at least one
    # capsule of the certified centerline tube. The path certificate also
    # has to cover the selected platform footprint around that tube.
    return any(_segment_distance(xy, a, b) + bound.stop_travel_m < segment.tube_radius_m
               for a, b in pairwise(segment.waypoints))
