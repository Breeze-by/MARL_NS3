"""ROS-direct Rooms H1.1 drive relay. Start it inside the sealed case launch.

HQ publishes full, volatile permit snapshots. Only the local typed action
server and the classified command chain can attribute a Twist to a FollowPath
UUID. The original A0 writers still reach cmd_vel directly and only the relay
forwards the remapped Nav2 writers.
"""

from collections import Counter, deque
from dataclasses import dataclass
from itertools import pairwise
import json
import math
import os
from pathlib import Path
import re
import time

from .exploration_fence import PROTECTED, SOUTH_POCKET, Command, FollowPathPermission, PlatformBound, Pose, Velocity, allows_command
from .exploration_segments import DoorLease, Intent, Ownership, Segment, RESOURCE, TRACKING_TUBE_M
from .resource_leasing import FRAME, RADIUS_M, ROBOTS, footprint_gap


NODE = 'exp03_h11_relay'
VERSION = 'exp03-rooms-h11-v1'
PERMIT_VERSION = 'exp03-h11-permit-v1'
PERMIT_TOPIC = '/exp03/h11/permits'
EVENTS = 'exploration-relay.jsonl'
CALIBRATION_SCHEMA = 'exp03-rooms-calibration-v1'
POST_STOP_S = 3.25
PERIOD_S = .02
AUTHORITY_S = .5
PERMIT_WALL_S = .35
PERMIT_SIM_S = .5
TRANSIT_MARGIN_M = .12
TRANSIT_SPEED_MPS = .30
# Frozen Rooms slam_toolbox configuration dates map->odom by this offset.
TF_LEAD_NS = 200_000_000
CORRECTION_SIM_S = .25
CORRECTION_WALL_S = 1.25
SAMPLE_WALL_S = .25
DRIVE_WALL_S = .50
DRIVE_SIM_S = .20
ZERO_RETRY_S = .25
ZERO = (0., 0.)
CAL_STEADY_S = .40
CAL_DRIVER_GAP_S = .075
STIMULUS_VERSION = 'exp03-straight-assay-v1'
STIMULUS_SOURCE = 'straight_assay'
# At 0.25 RTF, .02 G plus a .01 G clock tick is .12 wall seconds.
# That leaves room for the relay timer under the .25 s wall watchdog.
STIMULUS_PERIOD_G = .02
STIMULUS_MAX_SPAN_G = 4.
STIMULUS_BOUNDS = (-1.14, -5.425, 2.65, -2.80)
SAMPLE_HISTORY = 16
STATIC_TF_DEPTH = 64
ACTIVE = (1, 2, 3)
EXECUTING = 2
NS = 1_000_000_000
UNKNOWN_NAMES = {'_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_'}
BEHAVIOR_PUBLISHERS = 4


def private_topic(robot, source):
    return f'/{robot}/exp03/h11/{source}_cmd_vel'


def publisher_match(observed, expected):
    expected = Counter(expected)
    known = Counter(name for name in observed if not UNKNOWN_NAMES.intersection(name.split('/')))
    ready = len(observed) == sum(expected.values()) and known == expected
    return ready, bool(known - expected)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def stamp(message):
    return (message.sec * NS + message.nanosec) / NS


def fresh(value, now, limit):
    return value is not None and 0 <= now - value <= limit


def remember_sample(history, g, at, value):
    if history and (g < history[-1][0] or at <= history[-1][1]):
        return False
    if history and g == history[-1][0]:
        history[-1] = g, at, value
        return False
    history.append((g, at, value))
    return True


def pose_samples(odom, corrections, now_g, wall_ns, odom_sim_age, project):
    if now_g is None:
        return None, 'clock_unavailable'
    sample = next(((g, message) for g, at, message in reversed(odom)
                   if g > 0 and fresh(g, now_g, odom_sim_age) and fresh(at, wall_ns, SAMPLE_WALL_S * NS)), None)
    if sample is None:
        return None, 'odom_window'
    # Hold the map correction at its own source epoch. The robot position is
    # still measured at the odometry stamp, independently of the correction.
    correction = next(((source_g, at, header) for source_g, at, header in reversed(corrections)
                       if source_g >= 0 and fresh(source_g, now_g, CORRECTION_SIM_S)
                       and fresh(at, wall_ns, CORRECTION_WALL_S * NS)), None)
    if correction is None:
        return None, 'tf_window'
    result = project(*sample, correction[2])
    return ((result, correction), None) if result is not None else (None, 'tf_lookup')


def projected_pose(robot, g, point, heading):
    # Humble's tf2_geometry_msgs returns NumPy scalar coordinates.
    x, y = float(point.x), float(point.y)
    if all(map(number, (x, y, heading))):
        return Pose(robot, FRAME, g, x, y)
    return None


def axes(twist, *, measured=False):
    values = (twist.linear.x, twist.linear.y, twist.linear.z,
              twist.angular.x, twist.angular.y, twist.angular.z)
    if not all(map(number, values)):
        return None
    # Measured lateral slip contributes to speed. Nav2 commands may use x/z only.
    if measured:
        return math.hypot(*values[:3]), math.hypot(*values[3:])
    if any(values[i] for i in (1, 2, 3, 4)):
        return None
    return values[0], values[5]


def owner_from_wire(row, nav_lease):
    if row is None:
        return None
    robot, token, direction = (row[key] for key in ('robot', 'token', 'direction'))
    directions = (-1, 0, 1) if nav_lease else (-1, 1)
    if robot not in ROBOTS or type(token) is not int or token <= 0 or type(direction) is not int or direction not in directions:
        raise ValueError('invalid owner')
    # The relay only consumes identity, token and direction from Intent.
    return Ownership(Intent(robot, 0, 0, 0., 0, 0, None, None, 'crossing', direction), token)


@dataclass(frozen=True)
class Permit:
    seq: int
    issued_g: float
    expires_g: float
    owner: Ownership | None
    lease: DoorLease | None
    follow: FollowPathPermission | None
    nav_uuid: str | None = None


def decode_permit(row, robot, *, nav_lease=False):
    if row['version'] != PERMIT_VERSION or row['robot'] != robot:
        raise ValueError('invalid permit identity')
    seq, issued, expires = (row[key] for key in ('seq', 'issued_g', 'expires_g'))
    if (type(seq) is not int or seq < 0 or not all(map(number, (issued, expires)))
            or not 0 <= issued < expires <= issued + PERMIT_SIM_S):
        raise ValueError('invalid permit lifetime')
    owner = owner_from_wire(row['owner'], nav_lease)
    if owner is not None and owner.intent.robot != robot:
        raise ValueError('permit owner is from another robot')
    wire_lease = row['lease']
    lease = None
    if wire_lease is not None:
        holder, lease_id = owner_from_wire(wire_lease['owner'], nav_lease), wire_lease['lease_id']
        if holder is None or not isinstance(lease_id, str) or not lease_id:
            raise ValueError('invalid doorway lease')
        lease = DoorLease(holder, lease_id)
    wire_follow = row['follow_path']
    nav_uuid = row.get('nav_uuid')
    if nav_lease and wire_follow is not None:
        raise ValueError('direct FollowPath not enabled for NavigateToPose leasing')
    if nav_uuid is not None and (not nav_lease or not isinstance(nav_uuid, str)
                                 or not re.fullmatch('[0-9a-f]{32}', nav_uuid) or nav_uuid == '0' * 32
                                 or owner is None or lease is None or lease.owner != owner):
        raise ValueError('invalid NavigateToPose lease')
    follow = None
    if wire_follow is not None:
        uuid, accepted, row = (wire_follow[key] for key in ('uuid', 'accepted_g', 'segment'))
        phase, frame, resource, pose_g, checked, tube = (row[key] for key in (
            'phase', 'frame', 'resource', 'pose_g', 'checked_g', 'tube_radius_m'))
        waypoints = row['waypoints']
        if (owner is None or not isinstance(uuid, str) or re.fullmatch('[0-9a-f]{32}', uuid) is None
                or uuid == '0' * 32 or not all(map(number, (accepted, pose_g, checked, tube)))
                or not 0 <= pose_g <= checked <= accepted <= issued
                or not 0 < tube <= TRACKING_TUBE_M or frame != FRAME or resource != RESOURCE
                or phase not in ('pre_door', 'crossing', 'final') or not isinstance(waypoints, list)
                or len(waypoints) < 2 or not all(isinstance(p, list) and len(p) == 3
                                                  and all(map(number, p)) for p in waypoints)):
            raise ValueError('invalid FollowPath certificate')
        if (phase == 'crossing' and (lease is None or lease.owner != owner)) or (phase != 'crossing' and lease is not None):
            raise ValueError('FollowPath phase conflicts with lease')
        segment = Segment(owner, phase, tuple(map(tuple, waypoints)), pose_g, checked, lease, resource, frame, tube)
        follow = FollowPathPermission(uuid, segment, accepted, expires)
    return Permit(seq, issued, expires, owner, lease, follow, nav_uuid)


@dataclass(frozen=True)
class Stop:
    id: str
    earliest_g: float
    latest_g: float
    trigger_mps: float

    def reason(self, now, signed_mps, moving):
        if now < self.earliest_g:
            return None
        if now <= self.latest_g and moving and signed_mps is not None and abs(signed_mps) >= self.trigger_mps:
            return 'measured_speed'
        return 'deadline' if now >= self.latest_g else None


def load_profile(profile, window):
    bound = PlatformBound(**profile['bound'])
    mode = profile['mode']
    if (profile['version'] != VERSION or mode not in ('exploration', 'calibration')
            or not isinstance(bound.binding, str) or not bound.binding.strip()
            or not all(number(v) and v > 0 for v in (bound.body_radius_m, bound.stop_travel_m,
                           bound.max_linear_mps, bound.max_angular_radps, bound.max_sample_age_s))
            or bound.body_radius_m < RADIUS_M or bound.max_sample_age_s < PERIOD_S
            or (mode == 'exploration' and bound.stop_travel_m >= TRACKING_TUBE_M)):
        raise ValueError('invalid Rooms motion bound')
    if mode == 'exploration':
        if any(key in profile for key in ('stops', 'assay_bounds', 'stimulus')):
            raise ValueError('calibration fields in exploration')
        return bound, None, {}, None
    box = profile['assay_bounds']
    radius = bound.body_radius_m + bound.stop_travel_m
    # All assay centers must stay south of the southern staging pocket.
    if (len(box) != 4 or not all(map(number, box)) or box[3] >= SOUTH_POCKET[1]
            or min(box[2] - box[0], box[3] - box[1]) <= 2 * radius):
        raise ValueError('invalid southern assay bounds')
    stops = {}
    ids = set()
    for row in profile['stops']:
        robot = row['robot']
        stop = Stop(row['id'], row['earliest_g'], row['latest_g'], row['trigger_mps'])
        if (robot not in ROBOTS or robot in stops or not isinstance(stop.id, str) or not stop.id
                or stop.id in ids or not all(map(number, (stop.earliest_g, stop.latest_g, stop.trigger_mps)))
                or not window[0] <= stop.earliest_g < stop.latest_g <= window[1]
                or not 0 < stop.trigger_mps <= bound.max_linear_mps):
            raise ValueError('invalid isolated calibration stop')
        stops[robot] = stop
        ids.add(stop.id)
    if not stops:
        raise ValueError('calibration needs at least one stop')
    stimulus = profile.get('stimulus')
    if 'stimulus' in profile:
        if (not isinstance(stimulus, dict) or set(stimulus) != {'version', 'speed_mps', 'starts_g'}
                or stimulus['version'] != STIMULUS_VERSION
                or not isinstance(stimulus['starts_g'], dict) or set(stimulus['starts_g']) != stops.keys()
                or not number(stimulus['speed_mps']) or not 0 < stimulus['speed_mps'] <= bound.max_linear_mps <= .29
                or bound.max_angular_radps > 1.1 or bound.body_radius_m < .31 or bound.stop_travel_m < .20
                or any(box[i] < STIMULUS_BOUNDS[i] for i in (0, 1))
                or any(box[i] > STIMULUS_BOUNDS[i] for i in (2, 3))):
            raise ValueError('invalid isolated straight calibration stimulus')
        slots = []
        for robot, start in stimulus['starts_g'].items():
            stop = stops[robot]
            if (not number(start) or not window[0] <= start < stop.earliest_g
                    or not start + CAL_STEADY_S < stop.latest_g <= start + STIMULUS_MAX_SPAN_G
                    or stop.trigger_mps > stimulus['speed_mps']):
                raise ValueError('invalid straight calibration slot')
            slots.append((start, stop.latest_g))
        if any(end > start for (_, end), (start, _) in pairwise(sorted(slots))):
            raise ValueError('straight calibration slots overlap')
    return bound, tuple(box), stops, stimulus


def load_case(env):
    repo = Path(__file__).resolve().parents[2]
    ready = json.loads(Path(env['EXP02_READY']).read_text())
    case = (repo / ready['case_relative_phase']).resolve()
    case.relative_to(repo / 'local-runs')
    network = ready['network']
    session = network['session_id']
    if (any(Path(env[key]).resolve() != case for key in ('BASE01_RUN_DIR', 'GZ01_CASE'))
            or network['direct_reference'] is not True or network['mode'] != 'A'
            or network['ros_delay']['condition'] != 'A0' or env['ROS_DOMAIN_ID'] != '92'
            or env['NET01_SESSION_ID'] != str(session)
            or not all(ready[key] is True for key in ('execution_authorized',
                            'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise ValueError('Rooms relay requires its released A0 simulation case')
    order = json.loads((repo / ready['exp02']['workorder']).read_text())
    if order['rooms'] != ready['exp03_rooms']:
        raise ValueError('Rooms relay profile differs from the sealed workorder')
    bound, assay, stops, stimulus = load_profile(order['rooms'], order['window_g'])
    if stimulus is not None and (order['mode'] != 'fixed' or len(order['goals']) != 1
                                 or order['goals'][0]['release_g'] != 135
                                 or any(stop.latest_g + POST_STOP_S >= 135 for stop in stops.values())):
        raise ValueError('straight calibration requires only the late fixed-workorder placeholder')
    nav_lease = order['rooms'].get('execution') == 'nav_lease'
    if nav_lease and (order['mode'] != 'exploration' or assay is not None):
        raise ValueError('NavigateToPose leasing requires an exploration workorder')
    transit_window = None
    if order['rooms'].get('local_transit') is True:
        if not nav_lease or bound.max_linear_mps > TRANSIT_SPEED_MPS:
            raise ValueError('Local transit requires bounded NavigateToPose leasing')
        contract = ready['startup_contract']
        transit_window = tuple(contract[key] / NS for key in (
            'first_decision_ns', 'decision_permission_end_ns', 'decision_period_ns'))
    return case, session, bound, assay, stops, stimulus, nav_lease, transit_window


def straight_slot(stimulus, stops, robot, g):
    start = stimulus['starts_g'].get(robot)
    return start is not None and g is not None and start <= g < stops[robot].latest_g


class ActionSource:
    """Associate new smoother output with a drained, exclusive controller epoch."""

    def __init__(self):
        self.navigate = {}
        self.follow = {}
        self.nav_at = self.follow_at = 0
        self.uuid = None
        self.drained = False
        self.feedback = deque(maxlen=16)
        self.owned_raw = deque(maxlen=16)
        self.raw_at = self.raw_nonzero = self.smoother_at = self.smoother_zero = 0

    def status(self, endpoint, active, at):
        if endpoint == 'navigate':
            if at <= self.nav_at:
                return
            self.navigate, self.nav_at = active, at
            if active:
                self.drained = False
                self.owned_raw.clear()
            return
        if at <= self.follow_at:
            return
        uuid = next(iter(active)) if len(active) == 1 else None
        if uuid != self.uuid:
            self.drained = (uuid is not None and not self.follow and not self.navigate
                            and (not self.raw_nonzero or self.raw_nonzero < self.smoother_zero < at))
            self.feedback.clear()
            self.owned_raw.clear()
        self.follow, self.follow_at, self.uuid = active, at, uuid

    def raw(self, requested, at, wall_ns):
        if at <= self.raw_at:
            return
        self.raw_at = at
        if requested is None or any(requested):
            self.raw_nonzero = at
        if (requested is not None and any(requested) and self.drained and self.follow.get(self.uuid) == EXECUTING
                and any(self.follow_at <= feedback_at < at and fresh(feedback_at, wall_ns, PERMIT_WALL_S * NS)
                        for feedback_at in self.feedback)):
            self.owned_raw.append(at)

    def smoother(self, requested, at):
        if at <= self.smoother_at:
            return False
        self.smoother_at = at
        if requested == (0., 0.):
            self.smoother_zero = at
        return True

    def admits(self, source, at, wall_ns, limit, permit):
        if permit is None or permit.follow is None:
            # Ordinary motion runs as a NavigateToPose tree. Its nested
            # FollowPath has a different UUID and never receives a child tag.
            if permit is not None and permit.owner is not None:
                if not permit.nav_uuid or self.navigate != {permit.nav_uuid: EXECUTING}:
                    return False
            return (list(self.navigate.values()) == [EXECUTING] and self.nav_at < at
                and all(status == EXECUTING for status in self.follow.values()) and len(self.follow) <= 1)
        follow = permit.follow
        return (source == 'smoother' and self.drained and not self.navigate
                and self.follow == {follow.uuid: EXECUTING}
                and any(raw_at < at and fresh(raw_at, wall_ns, limit * NS) for raw_at in self.owned_raw))


def inside(box, pose, radius):
    x, y = pose.x, pose.y
    return box[0] + radius < x < box[2] - radius and box[1] + radius < y < box[3] - radius


@dataclass(frozen=True)
class DriverSample:
    g: float
    seq: int
    rx_g: float
    target: tuple
    at: int

    @classmethod
    def decode(cls, data, at):
        if len(data) != 14 or data[-1] != 1:
            return None
        g, seq, rx_g, x, z = data[:5]
        if not all(map(number, (g, seq, rx_g, x, z))) or not 0 <= rx_g <= g or seq < 0 or int(seq) != seq:
            return None
        return cls(g, int(seq), rx_g, (x, z), at)


class DriverWatch:
    """Track drive consumption independently of traffic on cmd_vel."""

    def __init__(self):
        self.latest = None
        self.progress = deque(maxlen=SAMPLE_HISTORY)
        self.samples = deque(maxlen=24)
        self.motion = self.zero = self.zero_at = None
        self.zero_acked = None
        self.motion_reported = False

    def observe(self, sample):
        old = self.latest
        if old is not None and sample.at <= old.at:
            return
        self.latest = sample
        if old is not None and (sample.g <= old.g or sample.seq < old.seq or sample.rx_g < old.rx_g
                                or (sample.seq == old.seq and (sample.rx_g, sample.target) != (old.rx_g, old.target))):
            self.progress.clear()
            self.samples.clear()
            self.zero_acked = None
            return
        self.samples.append(sample)
        if old is None or sample.seq == old.seq:
            return
        self.progress.append(sample)
        if self.zero is not None:
            seq, g, _, _ = self.zero
            if sample.target == ZERO and sample.seq > seq and (g is None or sample.rx_g >= g):
                self.zero_acked = sample

    @staticmethod
    def fresh_progress(sample, now_g, wall_ns):
        return fresh(sample.at, wall_ns, DRIVE_WALL_S * NS) and fresh(sample.rx_g, now_g, DRIVE_SIM_S)

    def ready(self, now_g, wall_ns):
        return (self.latest is not None and self.latest.target == ZERO and self.zero_acked is not None
                and self.fresh_progress(self.zero_acked, now_g, wall_ns))

    def begin_motion(self, now_g, wall_ns):
        self.motion = self.latest.seq, now_g, wall_ns
        self.motion_reported = False
        self.zero = None
        self.zero_acked = None

    def motion_live(self, now_g, wall_ns):
        _, g, at = self.motion
        return self.motion_consumed(now_g, wall_ns) is not None or (
            fresh(g, now_g, DRIVE_SIM_S) and fresh(at, wall_ns, DRIVE_WALL_S * NS))

    def motion_consumed(self, now_g, wall_ns):
        seq, g, _ = self.motion
        return next((sample for sample in reversed(self.progress)
                     if sample.seq > seq and g <= sample.rx_g and sample.target != ZERO
                     and self.fresh_progress(sample, now_g, wall_ns)), None)

    def steady_forward(self, now_g):
        seq, start_g, _ = self.motion
        previous_g, low, high = now_g, math.inf, -math.inf
        for sample in reversed(self.samples):
            if sample.g > now_g:
                continue
            linear, angular = sample.target
            low, high = min(low, linear), max(high, linear)
            if (sample.seq <= seq or sample.rx_g < start_g or previous_g - sample.g > CAL_DRIVER_GAP_S
                    or linear <= 0 or abs(angular) > .10 or high - low > .02):
                return False
            if now_g - sample.g >= CAL_STEADY_S:
                return True
            previous_g = sample.g
        return False

    def start_zero(self, now_g, now, *, force=False, probe=False):
        reprobe = (probe and self.zero_acked is not None and now_g >= self.zero_acked.rx_g
                   and now - self.zero_at >= ZERO_RETRY_S)
        if force or self.zero is None or reprobe:
            moving = self.motion is not None or (self.zero is not None and self.zero[3] and not self.zero_acked)
            self.motion = None
            self.zero = self.latest.seq if self.latest is not None else -1, now_g, now, moving
            self.zero_acked = None
            self.zero_at = now
            return True
        return False

    def stop_overdue(self, now_g, now):
        if self.zero is None or self.zero_acked:
            return False
        _, g, at, was_moving = self.zero
        return was_moving and (now - at > DRIVE_WALL_S or (g is not None and now_g - g > DRIVE_SIM_S))

    def retry_zero(self, now):
        if self.zero is not None and not self.zero_acked and now - self.zero_at >= ZERO_RETRY_S:
            self.zero_at = now
            return True
        return False


class DriveState:
    def __init__(self):
        self.action = ActionSource()
        self.driver = DriverWatch()
        self.permit = self.last = None
        self.nav_since = None
        self.drive_nav = (None, None)
        self.ordinary_uuid = None
        self.transit = self.transit_check = None
        self.odom = deque(maxlen=SAMPLE_HISTORY)
        self.corrections = deque(maxlen=SAMPLE_HISTORY)
        self.static_map_seen = False
        self.tf_issue = None
        self.seq = -1
        self.stopped = False
        self.graph = False
        self.graph_snapshot = None
        self.decision = None
        self.trial_started = self.trial_ended = False
        self.trial_stop_g = self.pose_g = None
        self.stimulus_last_g = None

    def received_permit(self, row, robot, at, *, nav_lease=False):
        permit = decode_permit(row, robot, nav_lease=nav_lease)
        if permit.seq <= self.seq:
            return
        if nav_lease:
            if permit.owner is not None or (permit.lease and permit.lease.owner.intent.robot == robot):
                self.ordinary_uuid = None
            previous = self.permit[0] if self.permit else None
            # Refreshing one lease must not invalidate its already forwarded Twist.
            if (previous is None or previous.nav_uuid != permit.nav_uuid or previous.lease != permit.lease
                    or permit.issued_g >= previous.expires_g or at - self.permit[1] > PERMIT_WALL_S * NS):
                self.nav_since = at if permit.nav_uuid else None
        self.seq = permit.seq
        self.permit = permit, at

    def local_clearance(self, source, pose, now_g, envelope, window):
        """Only continue an existing ordinary controller well clear of every resource.

        No command derives authority from an expired HQ snapshot. Its source
        stamp limits how long local continuation is possible after a lost heartbeat.
        """
        start, end, period = window
        if (not start <= now_g < end or source != 'smoother' or not self.ordinary_uuid
                or self.action.navigate != {self.ordinary_uuid: EXECUTING}
                or len(self.action.follow) != 1 or self.permit is None):
            return None
        previous = self.permit[0]
        if (previous.owner is not None or previous.follow is not None
                or (previous.lease and previous.lease.owner.intent.robot == pose.robot)
                or not 0 <= now_g - previous.issued_g < period):
            return None
        distance = min(footprint_gap(box, (pose.x, pose.y)) + RADIUS_M for box in PROTECTED)
        # Discount the full age of the actual odometry sample, in addition to
        # the unchanged stopping envelope and an extra stand-off margin.
        margin = distance - TRANSIT_SPEED_MPS * (now_g - pose.stamp_g) - envelope - TRANSIT_MARGIN_M
        return margin if margin > 0 else None


def guardian_allows(gateway, control, robot):
    guard = gateway.get('guards', {}).get(robot[2:], {})
    return (gateway.get('direct_reference') is True and gateway.get('connected') is True
            and gateway.get('failure', True) is None and guard.get('armed') is True
            and guard.get('fault', True) is None and guard.get('reason', True) is None
            and control.get('mode') == 'RUN' and control.get('failure', True) is None
            and control.get('expected_shutdown') is False and control.get('authority_exited') is False)


def metadata_executor():
    """Keep the metadata from Humble's original single DDS take."""
    from rclpy.executors import SingleThreadedExecutor

    class MetadataExecutor(SingleThreadedExecutor):
        def _take_subscription(self, sub):
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)

        async def _execute_subscription(self, sub, taken):
            if taken is not None:
                sub.callback(*taken)

    return MetadataExecutor()


def main():
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PointStamped, Twist
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_action_status_default, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock as ClockMessage
    from std_msgs.msg import Float64MultiArray, String
    from tf2_geometry_msgs import do_transform_point
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException

    case, session, bound, assay, stops, stimulus, nav_lease, transit_window = load_case(os.environ)
    envelope = bound.body_radius_m + bound.stop_travel_m

    class Relay(Node):
        def __init__(self, journal):
            super().__init__(NODE)
            self.journal = journal
            self.states = {r: DriveState() for r in ROBOTS}
            self.tf = {r: Buffer(cache_time=Duration(seconds=2.)) for r in ROBOTS}
            self.outputs = {r: self.create_publisher(Twist, f'/{r}/cmd_vel', 1) for r in ROBOTS}
            self.fault_pub = self.create_publisher(String, '/net01/guard_fault', 10)
            self.clocks = deque(maxlen=128)
            self.now_g = self.clock_progress = None
            self.authority = {}
            self.fault_reason = None
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            static_qos = QoSProfile(depth=STATIC_TF_DEPTH, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(ClockMessage, '/clock', self.on_clock, qos_profile_sensor_data)
            self.create_subscription(String, '/net01/gateway_state', self.on_gateway, latched)
            self.create_subscription(String, '/net01/time_control_state', self.on_control, latched)
            self.create_subscription(String, '/net01/guard_fault', self.on_fault, 10)
            if assay is None:
                self.create_subscription(String, PERMIT_TOPIC, self.on_permit, len(ROBOTS))
            for robot in ROBOTS:
                self.create_subscription(Odometry, f'/{robot}/odom', self.for_robot(self.on_odom, robot), qos_profile_sensor_data)
                self.create_subscription(Float64MultiArray, f'/{robot}/drive_diagnostics',
                                         self.for_robot(self.on_drive, robot), 10)
                # Avoid queuing a long tail of duplicate SLAM epochs while the
                # single-threaded executor processes drive diagnostics.
                self.create_subscription(TFMessage, f'/{robot}/tf', self.for_robot(self.on_tf, robot),
                                         3 if transit_window else 30)
                self.create_subscription(TFMessage, f'/{robot}/tf_static', self.for_robot(self.on_static, robot), static_qos)
                for kind, endpoint in (('navigate', 'navigate_to_pose'), ('follow', 'follow_path')):
                    self.create_subscription(GoalStatusArray, f'/{robot}/{endpoint}/_action/status',
                        self.for_robot(self.on_status, robot, kind), qos_profile_action_status_default)
                if assay is None:
                    self.create_subscription(FollowPath.Impl.FeedbackMessage, f'/{robot}/follow_path/_action/feedback',
                        self.for_robot(self.on_feedback, robot), 10)
                    self.create_subscription(Twist, f'/{robot}/cmd_vel_nav', self.for_robot(self.on_raw, robot), 10)
                for source in ('smoother', 'behavior'):
                    self.create_subscription(Twist, private_topic(robot, source),
                                             self.for_robot(self.on_command, robot, source), 1)
            self.create_timer(PERIOD_S, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.record('relay_start', schema=CALIBRATION_SCHEMA if assay is not None else VERSION,
                        binding=bound.binding, assay_bounds=assay, stops=list(stops), static_tf_depth=STATIC_TF_DEPTH,
                        stimulus=stimulus, local_transit_window=transit_window)

        @staticmethod
        def for_robot(callback, *keys):
            def receive(message, info):
                callback(*keys, message, info)
            return receive

        def record(self, event, **fields):
            self.journal.write(json.dumps(dict(kind=event, session_id=session, run_id=case.name, g=self.now_g or 0.,
                                               mono_ns=time.monotonic_ns(), **fields)) + '\n')

        @staticmethod
        def source(info, limit=None):
            at = info['source_timestamp']
            now = time.time_ns()
            return at if 0 < at <= now and (limit is None or fresh(at, now, limit * NS)) else None

        def on_clock(self, message, info):
            at = self.source(info, SAMPLE_WALL_S)
            now = stamp(message.clock)
            if at is None or (self.clocks and at <= self.clocks[-1][0]):
                return
            if self.now_g is not None and now < self.now_g:
                self.fault('clock_rollback')
                return
            if self.now_g is None or now > self.now_g:
                self.clock_progress = time.monotonic()
            self.now_g = now
            self.clocks.append((at, now))

        def on_gateway(self, message, info):
            self.on_authority('gateway', message, info)

        def on_control(self, message, info):
            self.on_authority('control', message, info)

        def on_authority(self, channel, message, info):
            at = self.source(info, AUTHORITY_S)
            if at is None or at <= self.authority.get(channel, (0, None))[0]:
                return
            row = json.loads(message.data)
            if row.get('session_id') == session:
                self.authority[channel] = at, row
                for robot in ROBOTS:
                    self.recheck(robot)

        def on_fault(self, message, _info):
            if self.fault_reason is None and json.loads(message.data).get('session_id') == session:
                self.fault_reason = 'a0_fault'
                for robot in ROBOTS:
                    self.stop(robot, self.fault_reason, force=True)

        def fault(self, reason, robot=None):
            if self.fault_reason is not None:
                return
            self.fault_reason = reason
            self.record('relay_fault', robot=robot, reason=reason)
            self.fault_pub.publish(String(data=json.dumps(dict(
                session_id=session, robot=robot, reason='exp03_h11:' + reason))))
            for name in ROBOTS:
                self.stop(name, reason, force=True)

        def on_permit(self, message, info):
            at = self.source(info, PERMIT_WALL_S)
            if at is None:
                return
            try:
                row = json.loads(message.data)
            except ValueError:
                row = {}
            if not isinstance(row, dict) or str(row.get('session_id')) != str(session):
                return
            robot = row.get('robot')
            if robot not in ROBOTS:
                return
            state = self.states[robot]
            try:
                state.received_permit(row, robot, at, nav_lease=nav_lease)
            except (KeyError, TypeError, ValueError, OverflowError):
                state.permit = None
                state.ordinary_uuid = None
            for name in ROBOTS:
                self.recheck(name)

        def on_odom(self, robot, message, info):
            state = self.states[robot]
            at = self.source(info, SAMPLE_WALL_S)
            if at is None or (state.odom and at <= state.odom[-1][1]):
                return
            if (message.header.frame_id != 'odom' or message.child_frame_id not in ('base_footprint', 'base_link')
                    or axes(message.twist.twist, measured=True) is None):
                state.odom.clear()
            else:
                remember_sample(state.odom, stamp(message.header.stamp), at, message)
            self.recheck(robot)

        def on_drive(self, robot, message, info):
            state = self.states[robot]
            if not state.graph:
                return
            at = self.source(info, DRIVE_WALL_S)
            if at is None:
                return
            sample = DriverSample.decode(message.data, at)
            if sample is None:
                return
            watch = state.driver
            was_acked = watch.zero_acked
            watch.observe(sample)
            if watch.zero_acked and not was_acked:
                self.record('driver_zero_consumed', robot=robot, driver_g=sample.g,
                            consumed_seq=sample.seq, rx_g=sample.rx_g, driver_dds_source_ns=sample.at)
            if watch.motion is not None and not watch.motion_reported:
                consumed = watch.motion_consumed(self.now_g, time.time_ns())
                if consumed is not None:
                    watch.motion_reported = True
                    self.record('driver_motion_consumed', robot=robot, driver_g=consumed.g, rx_g=consumed.rx_g,
                                consumed_seq=consumed.seq, target=consumed.target, driver_dds_source_ns=consumed.at)

        def on_tf(self, robot, message, info):
            state = self.states[robot]
            at = self.source(info, CORRECTION_WALL_S)
            if at is None:
                return
            for transform in message.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == ('map', 'odom'):
                    header = transform.header.stamp
                    source_g = (header.sec * NS + header.nanosec - TF_LEAD_NS) / NS
                    # Repeat publications of one SLAM epoch do not renew it.
                    if state.corrections and source_g <= state.corrections[-1][0]:
                        continue
                    if remember_sample(state.corrections, source_g, at, header):
                        self.tf[robot].set_transform(transform, robot)

        def on_static(self, robot, message, info):
            edges = []
            for transform in message.transforms:
                parent, child = transform.header.frame_id, transform.child_frame_id
                edge = dict(parent=parent, child=child, stamp_g=stamp(transform.header.stamp))
                if (parent, child) == (FRAME, 'map'):
                    self.tf[robot].set_transform_static(transform, robot)
                    self.states[robot].static_map_seen = True
                    t = transform.transform.translation
                    edge['translation'] = [t.x, t.y, t.z]
                edges.append(edge)
            self.record('tf_static_receipt', robot=robot, topic=f'/{robot}/tf_static', edges=edges,
                        dds_source_ns=info.get('source_timestamp'), dds_received_ns=info.get('received_timestamp'))

        def on_status(self, robot, kind, message, info):
            at = self.source(info)
            if at is not None:
                active = {bytes(item.goal_info.goal_id.uuid).hex(): item.status
                          for item in message.status_list if item.status in ACTIVE}
                state = self.states[robot]
                state.action.status(kind, active, at)
                if state.ordinary_uuid and state.action.navigate != {state.ordinary_uuid: EXECUTING}:
                    state.ordinary_uuid = None
                for name in ROBOTS if stimulus is not None else (robot,):
                    self.recheck(name)

        def on_feedback(self, robot, message, info):
            action = self.states[robot].action
            at = self.source(info, PERMIT_WALL_S)
            if at is not None and bytes(message.goal_id.uuid).hex() == action.uuid:
                action.feedback.append(at)

        def on_raw(self, robot, message, info):
            at = self.source(info, SAMPLE_WALL_S)
            if at is not None:
                self.states[robot].action.raw(axes(message), at, time.time_ns())

        def live_samples(self, robot, wall_ns):
            state = self.states[robot]
            state.tf_issue = None
            samples, reason = pose_samples(state.odom, state.corrections, self.now_g, wall_ns, bound.max_sample_age_s,
                                           lambda g, odom, header: self.project_pose(robot, g, odom, header))
            if reason == 'tf_lookup' and state.tf_issue and state.tf_issue['stage'] == 'projection':
                reason = 'invalid_pose_projection'
            return samples, reason

        def project_pose(self, robot, g, odom, correction_stamp):
            try:
                transform = self.tf[robot].lookup_transform(FRAME, 'odom', Time.from_msg(correction_stamp))
            except TransformException as error:
                self.states[robot].tf_issue = dict(stage='lookup', pose_g=g, correction_header_g=stamp(correction_stamp),
                                                   exception=type(error).__name__, message=str(error))
                return None
            point = do_transform_point(PointStamped(header=odom.header, point=odom.pose.pose.position), transform).point
            linear, angular = axes(odom.twist.twist, measured=True)
            def yaw(q):
                return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            heading = math.remainder(yaw(transform.transform.rotation) + yaw(odom.pose.pose.orientation), 2*math.pi)
            pose = projected_pose(robot, g, point, heading)
            if pose is None:
                self.states[robot].tf_issue = dict(stage='projection', pose_g=g, reason='nonfinite_pose')
                return None
            return pose, Velocity(g, linear, angular), odom.twist.twist.linear.x, heading

        def current_permit(self, robot, wall_ns):
            record = self.states[robot].permit
            if record is None:
                return None
            permit, at = record
            if (not fresh(at, wall_ns, PERMIT_WALL_S * NS)
                    or not permit.issued_g <= self.now_g < permit.expires_g):
                return None
            return permit

        def permitted(self, robot, source, velocity, at):
            wall_ns = time.time_ns()
            state = self.states[robot]
            if self.now_g is None:
                return 'clock_unavailable'
            if not fresh(self.clock_progress, time.monotonic(), SAMPLE_WALL_S):
                return 'clock_progress_stale'
            if (self.fault_reason is not None or state.stopped or not state.graph
                    or any(key not in self.authority or not fresh(self.authority[key][0], wall_ns, AUTHORITY_S * NS)
                           for key in ('gateway', 'control'))
                    or not guardian_allows(self.authority['gateway'][1], self.authority['control'][1], robot)):
                return 'a0_or_graph'
            if not fresh(at, wall_ns, SAMPLE_WALL_S * NS):
                return 'command_expired'
            samples, reason = self.live_samples(robot, wall_ns)
            if reason is not None:
                return reason
            (pose, measured, _, yaw), _ = samples
            permit = self.current_permit(robot, wall_ns) if assay is None else None
            fence_source = source
            state.transit_check = None
            if assay is not None:
                if robot not in stops or not inside(assay, pose, envelope):
                    return 'outside_calibration_scope'
                if stimulus is None:
                    if source != 'smoother':
                        return 'outside_calibration_scope'
                else:
                    if (source != STIMULUS_SOURCE or not straight_slot(stimulus, stops, robot, self.now_g)
                            or velocity.linear_mps != stimulus['speed_mps'] or velocity.angular_radps != 0.
                            or abs(yaw) > .10):
                        return 'outside_straight_stimulus'
                    if any(state.action.navigate or state.action.follow for state in self.states.values()):
                        return 'unexpected_action_during_stimulus'
                    # Reuse the fence's ordinary drive envelope for the locally classified command.
                    fence_source = 'smoother'
            elif permit is None:
                margin = (state.local_clearance(source, pose, self.now_g, envelope, transit_window)
                          if transit_window else None)
                if margin is None:
                    return 'permit_unavailable'
                state.transit_check = (pose.stamp_g, margin)
            follow = permit.follow if permit is not None else None
            nav_uuid = permit.nav_uuid if permit is not None else None
            if state.drive_nav[0] and state.drive_nav[0] != nav_uuid:
                return 'navigation_lease_revoked'
            if nav_uuid and at <= state.nav_since:
                return 'command_before_lease'
            if nav_uuid or (follow is not None and follow.segment.phase == 'crossing'):
                other_permits = (self.current_permit(other, wall_ns) for other in ROBOTS if other != robot)
                if any(other is not None and other.lease != permit.lease for other in other_permits):
                    return 'lease_conflict'
            if source != STIMULUS_SOURCE and not state.action.admits(source, at, wall_ns, SAMPLE_WALL_S, permit):
                return 'unverified_action'
            kwargs = {}
            if permit is not None:
                kwargs = dict(current_owner=permit.owner, current_lease=permit.lease,
                              current_nav_uuid=next(iter(state.action.navigate)) if nav_uuid else None,
                              current_follow_path_uuid=follow.uuid if follow else None, permission=follow)
            if not allows_command(robot=robot, now_g=self.now_g, pose=pose, measured=measured, bound=bound,
                                  command=Command(fence_source, velocity, follow.uuid if follow else None, nav_uuid), **kwargs):
                return 'fence_denied'
            return None

        def on_command(self, robot, source, message, info):
            if self.fault_reason is not None or stimulus is not None:
                return
            state = self.states[robot]
            at = self.source(info, SAMPLE_WALL_S)
            requested = axes(message)
            positive = requested is None or requested != ZERO
            if at is None or (source == 'smoother' and not state.action.smoother(requested, at)):
                self.stop(robot, 'unstamped_or_reordered_twist', denied=positive)
                return
            if requested is None or requested == ZERO:
                self.stop(robot, 'invalid_twist' if requested is None else 'input_zero', denied=positive)
                return
            g = next((g for clock_at, g in reversed(self.clocks) if clock_at <= at), None)
            if g is None:
                self.stop(robot, 'unverified_command_time', denied=True)
                return
            velocity = Velocity(g, *requested)
            self.check_graph(robot)
            self.calibration_stop(robot)
            self.forward(robot, source, velocity, at, message)

        def forward(self, robot, source, velocity, at, message):
            state = self.states[robot]
            reason = self.permitted(robot, source, velocity, at)
            if reason is not None:
                self.stop(robot, reason, denied=True)
                return
            wall_ns = time.time_ns()
            if state.last is None:
                if not state.driver.ready(self.now_g, wall_ns):
                    self.stop(robot, 'driver_zero_unverified', denied=True, probe=True)
                    return
                state.driver.begin_motion(self.now_g, wall_ns)
            elif not state.driver.motion_live(self.now_g, wall_ns):
                self.fault('driver_motion_unverified', robot)
                return
            self.outputs[robot].publish(message)
            state.last = source, velocity, at
            if nav_lease:
                permit = state.permit[0]
                state.drive_nav = (permit.nav_uuid, permit.lease.lease_id if permit.nav_uuid else None)
                if transit_window and state.transit_check is None and permit.owner is None and source == 'smoother':
                    state.ordinary_uuid = next(iter(state.action.navigate))
                self.record_transit(robot)
            requested = velocity.linear_mps, velocity.angular_radps
            if robot in stops and not state.trial_started and (abs(requested[0]) >= .02 or abs(requested[1]) >= .10):
                state.trial_started = True
                self.record('trial_start', trial_id=stops[robot].id, robot=robot, mode='deny',
                            command=requested, command_g=velocity.stamp_g, command_source_ns=at, command_source=source)
            self.decision(robot, 'forward_' + source)

        def record_transit(self, robot, stop_reason=None):
            state = self.states[robot]
            if state.transit_check is not None and stop_reason is None:
                pose_g, margin = state.transit_check
                if state.transit is None:
                    state.transit = state.ordinary_uuid, margin
                    self.record('local_transit_start', robot=robot, nav_uuid=state.ordinary_uuid, pose_g=pose_g,
                                last_hq_g=state.permit[0].issued_g, margin_m=margin)
                elif margin < state.transit[1]:
                    state.transit = state.ordinary_uuid, margin
            elif state.transit is not None:
                uuid, minimum = state.transit
                self.record('local_transit_end', robot=robot, nav_uuid=uuid, minimum_margin_m=minimum,
                            reason=stop_reason or 'hq_restored')
                state.transit = None

        def stimulate(self, robot):
            state = self.states[robot]
            g = self.now_g
            if (self.fault_reason is not None or state.stopped or not straight_slot(stimulus, stops, robot, g)
                    or (state.stimulus_last_g is not None and g - state.stimulus_last_g < STIMULUS_PERIOD_G)):
                return
            state.stimulus_last_g = g
            message = Twist()
            message.linear.x = stimulus['speed_mps']
            self.forward(robot, STIMULUS_SOURCE, Velocity(g, message.linear.x, 0.), self.clocks[-1][0], message)

        def decision(self, robot, reason):
            state = self.states[robot]
            if reason != state.decision:
                state.decision = reason
                detail = {}
                if reason in ('odom_window', 'tf_window', 'tf_lookup', 'invalid_pose_projection',
                              'clock_unavailable', 'clock_progress_stale'):
                    wall_ns = time.time_ns()
                    detail = dict(newest_odom_g=state.odom[-1][0] if state.odom else None,
                                  newest_odom_dds_age_s=(wall_ns - state.odom[-1][1]) / NS if state.odom else None,
                                  newest_tf_source_g=state.corrections[-1][0] if state.corrections else None,
                                  newest_tf_header_g=stamp(state.corrections[-1][2]) if state.corrections else None,
                                  newest_tf_dds_age_s=(wall_ns-state.corrections[-1][1]) / NS if state.corrections else None,
                                  static_map_seen=state.static_map_seen, tf_issue=state.tf_issue)
                elif reason.startswith('driver_') and state.driver.latest is not None:
                    sample = state.driver.latest
                    detail = dict(driver_g=sample.g, consumed_seq=sample.seq, rx_g=sample.rx_g, target=sample.target,
                                  driver_dds_source_ns=sample.at)
                if nav_lease:
                    detail['nav_uuid'], detail['lease_id'] = state.drive_nav
                self.record('drive', robot=robot, reason=reason, uuid=state.action.uuid, **detail)

        def stop(self, robot, reason, *, denied=False, force=False, probe=False):
            state = self.states[robot]
            moving = state.last is not None
            state.last = None
            if force or reason in ('a0_or_graph', 'shutdown'):
                state.ordinary_uuid = None
            self.record_transit(robot, reason)
            if (moving or force or denied) and state.driver.start_zero(
                    self.now_g, time.monotonic(), force=force or moving, probe=probe):
                self.outputs[robot].publish(Twist())
            self.decision(robot, self.fault_reason or reason)
            state.drive_nav = (None, None)

        def recheck(self, robot):
            last = self.states[robot].last
            if last is not None:
                if not self.states[robot].driver.motion_live(self.now_g, time.time_ns()):
                    self.fault('driver_motion_unverified', robot)
                    return
                reason = self.permitted(robot, *last)
                if reason is not None:
                    self.stop(robot, reason)
                elif transit_window:
                    self.record_transit(robot)

        def calibration_stop(self, robot):
            state = self.states[robot]
            if robot not in stops or self.now_g is None:
                return
            stop = stops[robot]
            wall_ns = time.time_ns()
            samples, _ = self.live_samples(robot, wall_ns)
            correction_detail = {}
            if samples is not None:
                (pose, measured, speed, yaw), (source_g, correction_at, header) = samples
                correction_detail = dict(correction_source_g=source_g, correction_header_g=stamp(header),
                                         correction_age_g=self.now_g - source_g,
                                         correction_dds_age_s=(wall_ns - correction_at) / NS)
                if state.pose_g != pose.stamp_g and all(map(number, (pose.x, pose.y, yaw))):
                    state.pose_g = pose.stamp_g
                    self.record('pose', robot=robot, frame=FRAME, pose_g=pose.stamp_g, xy=[pose.x, pose.y],
                                yaw=yaw, linear_mps=measured.linear_mps, angular_radps=measured.angular_radps,
                                **correction_detail)
            if state.stopped:
                if (state.trial_started and not state.trial_ended and state.trial_stop_g is not None
                        and self.now_g >= state.trial_stop_g + POST_STOP_S):
                    state.trial_ended = True
                    self.record('trial_end', robot=robot, trial_id=stop.id)
                return
            speed = speed if samples is not None and inside(assay, pose, envelope) else None
            moving = (state.last is not None and self.permitted(robot, *state.last) is None
                      and state.driver.motion_consumed(self.now_g, wall_ns) is not None
                      and state.driver.steady_forward(self.now_g))
            reason = stop.reason(self.now_g, speed, moving)
            if reason:
                source, command, at = state.last if state.last is not None else (None, None, None)
                state.stopped = True
                state.trial_stop_g = self.now_g
                self.record('trial_stop' if state.trial_started else 'trial_missed', robot=robot, trial_id=stop.id,
                            reason=reason, pose_g=pose.stamp_g if samples is not None else None, measured_mps=speed,
                            command=[command.linear_mps, command.angular_radps] if command else None,
                            command_g=command.stamp_g if command else None, command_source_ns=at,
                            command_source=source, **correction_detail)
                self.stop(robot, 'calibration_' + reason, force=True)

        def check_graph(self, robot):
            def names(endpoints):
                return [f'{e.node_namespace.rstrip("/")}/{e.node_name}' for e in endpoints]

            def pubs(topic):
                return names(self.get_publishers_info_by_topic(topic))

            behavior = private_topic(robot, 'behavior')
            expectations = {private_topic(robot, 'smoother'): [f'/{robot}/velocity_smoother'],
                            behavior: [f'/{robot}/behavior_server'] * BEHAVIOR_PUBLISHERS,
                            f'/{robot}/cmd_vel': [f'/{NODE}', '/base01_observer', '/net01_gateway_r'],
                            f'/{robot}/drive_diagnostics': [f'/{robot}/turtlebot3_diff_drive'],
                            f'/{robot}/follow_path/_action/status': [f'/{robot}/controller_server'],
                            f'/{robot}/navigate_to_pose/_action/status': [f'/{robot}/bt_navigator']}
            if assay is None:
                expectations.update({f'/{robot}/cmd_vel_nav': [f'/{robot}/controller_server'],
                                     f'/{robot}/follow_path/_action/feedback': [f'/{robot}/controller_server']})
            snapshot = {topic: sorted(pubs(topic)) for topic in expectations}
            checks = {topic: publisher_match(snapshot[topic], expected) for topic, expected in expectations.items()}
            ready = all(matched for matched, _ in checks.values())
            drive = names(self.get_subscriptions_info_by_topic(f'/{robot}/cmd_vel'))
            ready &= f'/{robot}/turtlebot3_diff_drive' in drive
            if assay is None:
                hq = pubs(PERMIT_TOPIC)
                ready &= hq in (['/headquarters_control'], ['/headquarters_control_rl'])
                snapshot[PERMIT_TOPIC] = sorted(hq)
            else:
                hq = []
            state = self.states[robot]
            state.graph = ready
            status = ready, snapshot
            if status != state.graph_snapshot:
                state.graph_snapshot = status
                self.record('graph', robot=robot, ready=ready, publishers=snapshot, drive=drive)
            for topic, (_, unexpected) in checks.items():
                if unexpected or (topic == behavior and len(snapshot[topic]) > BEHAVIOR_PUBLISHERS):
                    self.fault('unexpected_publisher:' + topic, robot)
                    return
            resolved = [p for p in hq if not UNKNOWN_NAMES.intersection(p.split('/'))]
            if len(resolved) > 1 or set(resolved) - {'/headquarters_control', '/headquarters_control_rl'}:
                self.fault('unexpected_permit_publisher', robot)

        def tick(self):
            for robot in ROBOTS:
                self.check_graph(robot)
                self.calibration_stop(robot)
                self.recheck(robot)
                if stimulus is not None:
                    self.stimulate(robot)
                watch = self.states[robot].driver
                now = time.monotonic()
                if self.fault_reason is None and watch.stop_overdue(self.now_g, now):
                    self.fault('driver_stop_unverified', robot)
                if watch.retry_zero(now):
                    self.outputs[robot].publish(Twist())

    # Keep ROS valid while publishing the final zero on the normal SIGINT path.
    from rclpy.signals import SignalHandlerOptions
    with (case / EVENTS).open('x', buffering=1) as journal:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        relay = Relay(journal)
        executor = metadata_executor()
        executor.add_node(relay)
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            for robot in ROBOTS:
                relay.stop(robot, 'shutdown', force=True)
            relay.record('relay_end')
            executor.shutdown()
            relay.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
