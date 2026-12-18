"""Opt-in HQ owner for the Rooms H1.1 doorway, on the original F0 decision slots.

The relay independently fences ordinary Nav2 motion and consumes the latest
session-bound permit together with its local, actual FollowPath ownership.
Only the original A0 safety client registers a child UUID. HQ motion evidence
comes from received odometry, TF and peer state.
"""

from dataclasses import asdict, dataclass, field, replace
from functools import partial
from itertools import pairwise
import json
import math
from numbers import Real

from multi_robot_exploration.allocation import JointAction, WAIT, frozen
from multi_robot_exploration.joint import choice_to_slot, slot_mask

from . import exploration_certificate, exploration_segments as segments, exploration_shadow
from .exploration_children import SCHEMA as CHILD_SCHEMA, ChildKey, ChildLifecycle
from .exploration_fence import PROTECTED, PlatformBound, _segment_distance
from .resource_leasing import (CLEAR_SAMPLES, MAX_CLEAR_GAP_S, MAX_POSE_AGE_S,
                               MONITOR_PERIOD_S, NAV_RADIUS_M, RADIUS_M, ROBOTS, finite,
                               footprint_gap, swept_path_touches)

PERMIT_TOPIC = '/exp03/h11/permits'
PERMIT_VERSION = 'exp03-h11-permit-v1'
PERMIT_PERIOD_WALL_S = .10
PERMIT_TTL_S = .25
PROGRESS_STEP_M = .05
PROGRESS_TIMEOUT_S = 10.
POSE_LOSS_TIMEOUT_S = .50
RESPONSE_TIMEOUT_S = 2.
STILL_LINEAR_M_S = .02
STILL_ANGULAR_RAD_S = .08
PEER_TIME = 'peer-e2e-time-sim-business-v1'


def _finite_real(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def stationary(velocity):
    vx, vy, omega = velocity
    return math.hypot(vx, vy) <= STILL_LINEAR_M_S and abs(omega) <= STILL_ANGULAR_RAD_S


@dataclass
class _Samples:
    poses: dict
    peer_xy: dict
    peer_g: dict
    velocities: dict

    def stamp_pair(self, robot):
        return self.poses[robot][3], self.peer_g[robot]

    def still(self, robot):
        return stationary(self.velocities[robot])


@dataclass
class _Parent:
    owner: segments.Ownership
    phase: str = 'park'
    key: ChildKey | None = None
    nav_uuid: str | None = None
    entry_g: float | None = None
    segment: segments.Segment | None = None
    accepted_g: float | None = None
    sent_g: float | None = None
    closed_g: float | None = None
    raw_status: int | None = None
    closure: str | None = None
    parked: segments.Parked | None = None
    cleared: segments.ClearedDoor | None = None
    stopped: str | None = None
    missing_since: float | None = None
    last_progress_g: float | None = None
    progress_m: float = 0.
    last_pose_g: float | None = None
    entered_door: bool = False
    monitor_ok: bool = False
    clear: list = field(default_factory=list)
    wait_reason: str | None = None

    @property
    def robot(self):
        return self.owner.intent.robot


class ExplorationCoordinator:
    """One original reservation and at most one A0-owned child in the doorway."""

    def __init__(self, node, startup, safety, bound, *, publish, prepare_send, send, peer_fresh,
                 certify=exploration_certificate.certify, observe=exploration_shadow.observe_routes,
                 one_bend=False):
        self.node, self.startup, self.bound = node, startup, bound
        self.publish, self.prepare_send, self.peer_fresh = publish, prepare_send, peer_fresh
        self.certify, self.observe = certify, observe
        self.one_bend = one_bend
        self.session_id = safety.session_id
        self.parent = self.lease = None
        self.sequence = 0
        self.last_heartbeat_ns = 0
        self.paused = False
        self.children = ChildLifecycle(node.allocator, safety, send=send,
                                       record=self._child_event, now=node.now,
                                       fault=self._child_fault, lock=node.lock)

    @property
    def allocator(self):
        return self.node.allocator

    def _event(self, event, parent=None, **fields):
        if parent is not None:
            owner = parent.owner
            fields = dict(robot=parent.robot, token=owner.token, target=owner.intent.target,
                          phase=parent.phase, uuid=parent.key.uuid if parent.key else parent.nav_uuid,
                          lease_id=self.lease.lease_id if self.lease else None, **fields)
        self.node.record(dict(kind='exp03_h11_' + event, sim=self.node.now(), resource=segments.RESOURCE,
                              session_id=self.session_id, **fields))

    def _window(self, now):
        contract = self.startup.contract
        ns = round(now * 1_000_000_000)
        return (not self.paused and not self.allocator.halted and self.startup.failure is None
                and contract['first_decision_ns'] <= ns < contract['decision_permission_end_ns'])

    def _fresh(self, stamp, now):
        max_age = min(MAX_POSE_AGE_S, self.bound.max_sample_age_s)
        return (_finite_real(stamp) and stamp > 0
                and 0 <= round(now * 1e9) - round(stamp * 1e9) <= round(max_age * 1e9))

    def _native(self, robot, now):
        native = self.allocator.robots[robot]
        if (not self._fresh(native.stamp, now) or native.pose is None or len(native.pose) != 3
                or not all(map(_finite_real, native.pose)) or native.velocity is None
                or len(native.velocity) != 3 or not all(map(_finite_real, native.velocity))):
            return None
        return (*map(float, native.pose), float(native.stamp)), tuple(map(float, native.velocity))

    def _samples(self, now):
        peer = self.node.peer_keepout_state
        if (peer is None or peer.get('time_contract') != PEER_TIME
                or peer.get('odom_receipt_clock_basis') != 'ros-sim-v1'
                or not self._fresh(peer.get('generated_sim'), now)
                or not self.peer_fresh(peer, now)):
            return None
        poses, peer_xy, peer_g, velocities = {}, {}, {}, {}
        for robot in ROBOTS:
            native = self._native(robot, now)
            xy, stamp = peer['poses'][robot], peer['odom_stamps'][robot]
            if (native is None or not self._fresh(stamp, now) or len(xy) != 2 or not all(map(finite, xy))
                    or math.dist(native[0][:2], xy) > self.bound.body_radius_m - NAV_RADIUS_M):
                return None
            poses[robot], velocities[robot] = native
            peer_xy[robot], peer_g[robot] = tuple(xy), stamp
        return _Samples(poses, peer_xy, peer_g, velocities)

    def _touches(self, box, sample, robot):
        radius = self.bound.body_radius_m + self.bound.stop_travel_m
        return any(footprint_gap(box, xy) <= radius - RADIUS_M
                   for xy in (sample.poses[robot][:2], sample.peer_xy[robot]))

    def _protected_route(self, points):
        margin = self.bound.body_radius_m + self.bound.stop_travel_m - RADIUS_M
        for box in PROTECTED:
            expanded = tuple(value + (-margin if i < 2 else margin) for i, value in enumerate(box))
            if swept_path_touches(expanded, points):
                return True
        return False

    def _other_occupants(self, sample, robot):
        return [peer for peer in ROBOTS if peer != robot
                and any(self._touches(box, sample, peer) for box in PROTECTED)]

    def _certificate(self, segment, sample):
        # The existing checker adds its S01 body radius to the provided tube.
        # Widen the checked map corridor for the Rooms body margin while leaving
        # the motion permit and its tracking tube at their original dimensions.
        extra = self.bound.body_radius_m - RADIUS_M
        checked = replace(segment, tube_radius_m=segment.tube_radius_m + extra) if extra else segment
        return self.certify(self.node, checked, sample.poses)

    def _certified(self, parent, now, sample):
        """Admit an exact segment against the current snapshot."""
        certificate = None

        def check(segment):
            nonlocal certificate
            certificate, evidence = self._certificate(segment, sample)
            self._event('certificate', parent, certificate_phase=segment.phase,
                        passed=certificate is not None, evidence=evidence)
            return certificate is not None

        own = sample.poses[parent.robot]
        if parent.cleared is not None:
            options = self._final_paths(parent, own)
            if not options:
                return None, None, 'exact_frontier_path_unavailable'
            for route in options:
                decision = segments.admit_final(parent.owner, parent.cleared, now_g=now, poses=sample.poses,
                                                waypoints=route, lease=self.lease,
                                                prior_motion_fenced=True, certify=check)
                if decision.segment is not None:
                    break
        else:
            lease = self.lease
            if parent.parked and lease is None:
                lease = segments.DoorLease(parent.owner, f'{self.session_id}:{segments.RESOURCE}:{parent.robot}:{parent.owner.token}')
            decision = segments.admit(parent.owner.intent, owner=parent.owner, now_g=now, poses=sample.poses,
                                      prior_motion_fenced=True, parked=parent.parked, lease=lease, certify=check,
                                      one_bend=self.one_bend)
        return decision.segment, certificate, decision.reason

    @staticmethod
    def _final_paths(parent, own):
        """New measured connector to the exact goal or the original exit-side suffix."""
        intent = parent.owner.intent
        start, target = tuple(own[:3]), intent.target
        if start[:2] == target:
            return ()
        direct = (start, (*target, math.atan2(target[1]-start[1], target[0]-start[0])))
        # Keep the suffix beyond the exit anchor, including the exact original end.
        cut = segments.CENTER[1] + intent.direction * segments.PARK_OFFSET_M
        suffix = [target]
        for point in reversed(intent.route[:-1]):
            if (point[1] - cut) * intent.direction < 0:
                break
            if point != suffix[-1]:
                suffix.append(point)
        suffix.reverse()
        nearest = min(range(len(suffix)), key=lambda i: math.dist(start[:2], suffix[i]))
        xy = [start[:2], *(p for i, p in enumerate(suffix[nearest:]) if i or p != start[:2])]
        via = (start, *((*b, math.atan2(b[1]-a[1], b[0]-a[0])) for a, b in pairwise(xy)))
        return (direct,) if via == direct else (direct, via)

    def _classify(self, intent, now, sample):
        robot = intent.robot
        native = self._native(robot, now)
        if not self._window(now) or native is None:
            return 'defer', 'decision_or_pose_unavailable'
        xy = native[0][:2]
        if intent.route_class == 'crossing':
            if self.parent is not None:
                return 'defer', 'staging_owner_busy'
            if robot in self.node.goal_handles or sample is None:
                return 'defer', 'prior_motion_or_common_pose_unresolved'
            if self._other_occupants(sample, robot):
                return 'defer', 'nonowner_protected_occupancy'
            if self._touches(segments.BOUNDS, sample, robot):
                return 'defer', 'original_start_touches_door'
            tentative = _Parent(segments.Ownership(intent, intent.observed_token + 1))
            segment, _, reason = self._certified(tentative, now, sample)
            if segment is None and not (reason == 'park_confirmation_required'
                                        and self.node.shared_navigation_map_active and sample.still(robot)):
                return 'defer', reason
            return 'stage', None
        # A missing F0 route can be routine during local-map startup. The chord
        # is a conservative dispatch screen; the relay still fences all actual
        # replacement paths and behaviors at the protected boundary.
        if (intent.route_class == 'touches' or self._protected_route(intent.route or (xy, intent.target))
                or self._protected_route((xy,))):
            return 'defer', ('local_route_unavailable_near_protected' if intent.route is None
                             else 'protected_route_without_confirmed_crossing')
        return 'navigate_to_pose', None

    @staticmethod
    def _dispatch_view(observation, action, dispositions):
        if 'defer' not in dispositions.values():
            return observation, action
        choices = tuple(WAIT if dispositions.get(row['id']) == 'defer' else choice
                        for row, choice in zip(observation['robots'], action.choices, strict=True))
        masks = tuple(tuple(legal and index == selected for index, legal in enumerate(mask))
                      for mask, selected in zip(observation['action_mask'], choices, strict=True))
        view = frozen(dict(observation, action_mask=masks, valid_counts=tuple(map(sum, masks)),
                           wait_mask=tuple(r['state'] == 'idle' and not any(mask)
                                           for r, mask in zip(observation['robots'], masks, strict=True))))
        if any(not slot_mask(view, row, choices[:row])[choice_to_slot(choice)]
               for row, choice in enumerate(choices)):
            raise RuntimeError('H1.1 dispatch no longer satisfies the original joint mask')
        return view, JointAction(action.decision_id, action.map_version, choices)

    def allocate_common(self):
        """The original HQ decision preconditions, selector call and native apply/send seams."""
        node = self.node
        with node.ledger.call('ros_joint_decision_attempt'):
            with node.lock:
                now = node.now()
                self.allocator.tick(now)
                if self.allocator.halted:
                    return dict(state='halted', proposals={}, rejected={})
                if node.decisions >= node.config['episode_decisions']:
                    node.halt('decision_budget')
                    return dict(state='decision_budget', proposals={}, rejected={})
                missing = [r.name for r in self.allocator.robots.values() if r.pose is None]
                if self.allocator.map is None or missing:
                    node.record(dict(kind='rl_wait_observation', sim=now, missing_map=self.allocator.map is None,
                                     missing_robots=missing, pose_tf_errors=node.pose_tf_errors))
                    node.dispatch_requested_cancels()
                    return dict(state='awaiting_observation', proposals={}, rejected={})
                ages = {r.name: now-r.stamp for r in self.allocator.robots.values()}
                if any(age > 2 for age in ages.values()):
                    node.record(dict(kind='rl_wait_fresh_state', sim=now, pose_ages_s=ages,
                                     pose_tf_errors=node.pose_tf_errors))
                    node.dispatch_requested_cancels()
                    return dict(state='awaiting_fresh_state', proposals={}, rejected={})
                observation, routes = self.observe(self.allocator)
                if node.joint_participation:
                    observation = dict(observation, joint_assignment_rule='maximum-participation-v1')
                node.ledger.add('ros_allocator_observation_build')
                action = node.policy.select(observation)
                intents = segments.capture_intents(observation, action, routes)
                now = node.now()
                sample = self._samples(now)
                dispositions, staged = {}, None
                for intent in intents:
                    if intent.choice < 0:
                        continue
                    disposition, reason = self._classify(intent, now, sample)
                    if disposition in ('stage', 'await_fresh'):
                        if staged is None:
                            staged = intent
                        else:
                            disposition, reason = 'defer', 'same_slot_staging_owner'
                    dispositions[intent.robot] = disposition
                    self._event('intent', robot=intent.robot, decision_id=intent.decision_id,
                                map_version=intent.map_version, intent_index=intent.choice, target=intent.target,
                                route=intent.route, route_class=intent.route_class, direction=intent.direction,
                                disposition=disposition, reason=reason)
                view, dispatched = self._dispatch_view(observation, action, dispositions)
                proposals, rejected = self.allocator.apply(view, dispatched)
                node.decisions += 1
                node.record(dict(kind='rl_joint_action', sim=node.now(), decision=node.decisions,
                                 decision_id=action.decision_id, map_version=action.map_version,
                                 choices=action.choices, dispatch_choices=dispatched.choices, rejected=rejected))
                if rejected and node.arm == 'rl':
                    raise ValueError('PPO joint action rejected: ' + str(rejected))
                if staged and staged.robot in proposals:
                    target, token = proposals[staged.robot]
                    if (target, token) != (staged.target, staged.observed_token + 1):
                        raise RuntimeError('H1.1 rejected a mismatched original reservation')
                    dispositions[staged.robot] = self._reserve(staged, token, dispositions[staged.robot])
                node.dispatch_requested_cancels()
            for robot, (target, token) in proposals.items():
                if dispositions[robot] == 'navigate_to_pose':
                    node.send_goal(robot, target, token)
            return dict(state='applied', proposals=proposals, rejected=rejected, action=action)

    def _reserve(self, intent, token, disposition):
        self.parent = _Parent(segments.Ownership(intent, token),
                               phase='await_fresh' if disposition == 'await_fresh' else 'park')
        self._event('parent_reserved', self.parent, decision_id=intent.decision_id,
                    map_version=intent.map_version, intent_index=intent.choice)
        return disposition

    def _publish(self, now, *, fresh_motion=False, nav_uuid=None):
        now = round(now * 1_000_000_000) / 1_000_000_000
        parent = self.parent
        expiry = now + PERMIT_TTL_S
        owner = (dict(robot=parent.robot, token=parent.owner.token, direction=parent.owner.intent.direction)
                 if parent else None)
        lease = dict(owner=owner, lease_id=self.lease.lease_id) if self.lease else None
        follow = None
        if (fresh_motion and parent and parent.monitor_ok and parent.accepted_g is not None and self._window(now)
                and parent.stopped is None and self.children.accepted_child(parent.robot) == parent.key):
            path = parent.segment
            follow = dict(uuid=parent.key.uuid, accepted_g=parent.accepted_g,
                          segment=dict(phase=path.phase, frame=path.frame, resource=path.resource,
                                       waypoints=path.waypoints, pose_g=path.pose_g, checked_g=path.checked_g,
                                       tube_radius_m=path.tube_radius_m, goal_tolerance_m=path.goal_tolerance_m))
        self.sequence += 1
        for robot in ROBOTS:
            owns = parent is not None and robot == parent.robot
            self.publish(dict(version=PERMIT_VERSION, session_id=self.session_id, robot=robot,
                              seq=self.sequence, issued_g=now, expires_g=expiry, lease=lease,
                              owner=owner if owns else None, follow_path=follow if owns else None,
                              nav_uuid=nav_uuid if owns else None))

    def _child_event(self, row):
        self.node.record(row)
        parent = self.parent
        if parent is None or (row['schema'], row['robot'], row['token']) != (
                CHILD_SCHEMA, parent.robot, parent.owner.token):
            raise RuntimeError('H1.1 child evidence has no matching HQ parent')
        kind = row['kind'].removeprefix('exp03_exploration_child_')
        if kind == 'prepared':
            parent.key = ChildKey(row['ht_row_index'], row['robot'], row['token'], row['request_uuid'])
        elif kind == 'a0_ack' and row['evidence_kind'] == 'response' and row['disposition'] == 'accepted':
            # accepted_child() still independently requires actual acceptance
            # and the original reservation. An ACK can also confirm rejection.
            parent.accepted_g = row['sim']
        elif kind == 'result':
            parent.raw_status = row['raw_status']
            parent.monitor_ok = False
            self.allocator.tick(row['sim'])
            self._publish(row['sim'])
        elif kind == 'closed':
            parent.closed_g, parent.closure = row['sim'], row['outcome']

    def _child_fault(self, key, reason):
        self._event('child_fault', self.parent, reason=reason)
        if not self.allocator.halted:
            self.node.halt('exp03_h11_' + reason)

    def _submit(self, parent, segment, certificate):
        def preflight(key):
            payload = self.prepare_send(key, certificate)
            if payload is None or not self._window(self.node.now()):
                return None
            parent.phase, parent.segment, parent.sent_g = segment.phase, segment, self.node.now()
            parent.key = parent.accepted_g = parent.closed_g = parent.raw_status = parent.closure = None
            parent.last_pose_g = parent.last_progress_g = parent.missing_since = parent.wait_reason = None
            parent.progress_m = 0.
            parent.monitor_ok = False
            parent.clear.clear()
            if segment.lease is not None:
                self.lease = segment.lease
                self._event('lease_acquired', parent, parked_g=parent.parked.stamp_g)
            return payload

        return self.children.submit(segment, preflight=preflight)

    def _stop(self, parent, reason):
        if parent.stopped is not None:
            return
        parent.stopped, parent.monitor_ok = reason, False
        self._event('pause', parent, reason=reason)
        try:
            self._publish(self.node.now())
        finally:
            if parent.key is not None:
                self.children.revoke(parent.key, reason)

    def pause(self, reason):
        """Disable future dispatch and revoke the exact outstanding child, if any."""
        with self.node.lock:
            self.paused = True
            if self.parent is not None:
                self._stop(self.parent, reason)
            self._publish(self.node.now())

    def _track(self, parent, now, sample):
        parent.monitor_ok = False
        if parent.stopped is not None:
            return
        key = self.children.accepted_child(parent.robot)
        if key is None or key != parent.key:
            if now - parent.sent_g > RESPONSE_TIMEOUT_S:
                self._stop(parent, 'child_acceptance_unresolved')
            return
        if sample is None:
            if parent.missing_since is None:
                parent.missing_since = now
            elif now - parent.missing_since >= POSE_LOSS_TIMEOUT_S:
                self._stop(parent, 'fresh_reconciled_pose_unavailable')
            return
        parent.missing_since = None
        pose = sample.poses[parent.robot]
        xy, stamp = pose[:2], pose[3]
        if parent.last_pose_g is not None and stamp < parent.last_pose_g:
            self._stop(parent, 'regressed_progress_pose')
            return
        lengths, offset = [], 0.
        for a, b in pairwise(parent.segment.waypoints):
            distance = _segment_distance(xy, a, b)
            length = math.dist(a[:2], b[:2])
            along = 0. if length == 0 else sum((xy[i]-a[i])*(b[i]-a[i]) for i in (0, 1)) / length
            lengths.append((distance, offset + min(length, max(0., along))))
            offset += length
        distance, progress = min(lengths)
        if distance + self.bound.stop_travel_m >= parent.segment.tube_radius_m:
            self._stop(parent, 'left_certified_stopping_tube')
            return
        if stamp > parent.accepted_g and (parent.last_pose_g is None or stamp > parent.last_pose_g):
            parent.last_pose_g = stamp
            if parent.last_progress_g is None or progress - parent.progress_m >= PROGRESS_STEP_M:
                parent.last_progress_g, parent.progress_m = stamp, progress
            elif stamp - parent.last_progress_g >= PROGRESS_TIMEOUT_S:
                self._stop(parent, 'no_measured_path_progress')
                return
            if parent.phase == 'crossing' and not parent.entered_door and self._touches(segments.BOUNDS, sample, parent.robot):
                parent.entered_door = True
                self._event('door_entry', parent, pose=pose, peer_pose_g=sample.peer_g[parent.robot])
        parent.monitor_ok = parent.last_pose_g is not None

    def _collect(self, parent, sample, *, after, side=0, parking=False, samples=None):
        """Require distinct native and peer source samples, after real closure."""
        if samples is None:
            samples = parent.clear
        robot = parent.robot
        entry_side = -parent.owner.intent.direction
        xy = sample.poses[robot][:2] if sample else None
        park = (segments.CENTER[0], segments.CENTER[1] + entry_side * segments.PARK_OFFSET_M)
        if (sample is None or not sample.still(robot) or self._other_occupants(sample, robot)
                or self._touches(segments.BOUNDS, sample, robot)
                or (parking and (math.dist(xy, park) > segments.GOAL_TOLERANCE_M
                                 or math.dist(sample.peer_xy[robot], park) > segments.GOAL_TOLERANCE_M))
                or (side and any(side * (p[1] - segments.CENTER[1]) <= 0
                                 for p in (xy, sample.peer_xy[robot])))):
            samples.clear()
            return False
        stamps = sample.stamp_pair(robot)
        if min(stamps) <= after:
            return False
        if samples:
            delta = tuple(a - b for a, b in zip(stamps, samples[-1]['stamps'], strict=True))
            if min(delta) < 0 or max(delta) > MAX_CLEAR_GAP_S:
                samples.clear()
            elif min(delta) == 0:
                return False
        samples.append(dict(stamps=stamps, pose=sample.poses[robot], peer_xy=sample.peer_xy[robot],
                            velocity=sample.velocities[robot]))
        return len(samples) == CLEAR_SAMPLES

    def _end(self, parent):
        state = self.allocator.robots[parent.robot]
        # Intermediate attempts never reach the Allocator as successes or as
        # rejected frontier goals. Cancel an unfinished reservation on closure.
        if (state.state, state.token, state.target, state.uuid) == (
                'pending', parent.owner.token, parent.owner.intent.target, None):
            self.allocator.tick(self.node.now())
            self.allocator.finish(parent.robot, parent.owner.token, 'canceled')
        self._event('parent_closed', parent, reason=parent.stopped, closure=parent.closure,
                    raw_status=parent.raw_status)
        self.parent = None

    def _advance(self, parent, now, sample):
        if sample is not None and self._other_occupants(sample, parent.robot):
            if self.lease is not None and any(self._touches(segments.BOUNDS, sample, peer)
                                               for peer in ROBOTS if peer != parent.robot):
                self._event('nonowner_door_occupancy', parent)
                if not self.allocator.halted:
                    self.node.halt('exp03_h11_nonowner_door_occupancy')
            elif self.children.current(parent.robot) is not None:
                self._stop(parent, 'nonowner_protected_occupancy')
        state = self.allocator.robots[parent.robot]
        timeout = self.allocator.task_timeout_s
        final_closed = parent.phase == 'final' and parent.closed_g is not None
        if not final_closed and (state.token, state.target) != (parent.owner.token, parent.owner.intent.target):
            self._stop(parent, 'original_reservation_changed')
        if state.started is not None and timeout is not None and now - state.started > timeout:
            self._stop(parent, 'original_task_timeout')
        if not self._window(now) or state.cancel_requested:
            self._stop(parent, 'window_closed_or_original_cancel')
        if self.children.current(parent.robot) is not None:
            self._track(parent, now, sample)
            return

        if parent.closed_g is not None and (parent.closure != 'terminal' or parent.raw_status != 4):
            self._stop(parent, parent.closure if parent.closure != 'terminal' else 'child_terminal_failure')
        if final_closed:
            self._end(parent)
            return
        if parent.phase == 'crossing':
            if parent.closed_g is None or self.lease is None:
                raise RuntimeError('Crossing lost its result handoff or exclusive lease')
            if parent.stopped is None and not parent.entered_door:
                self._stop(parent, 'crossing_entry_not_measured')
            success = parent.stopped is None and parent.raw_status == 4
            side = parent.owner.intent.direction if success else 0
            if not self._collect(parent, sample, after=parent.closed_g, side=side):
                return
            self._event('lease_released', parent, clear_samples=tuple(parent.clear), raw_status=parent.raw_status,
                        child_closed_g=parent.closed_g, crossed=success)
            parent.cleared = segments.ClearedDoor(self.lease, parent.clear[-1]['pose'][3])
            self.lease = None
            parent.phase = 'exit_clear'
            parent.clear = []
        if parent.stopped is not None:
            self._end(parent)
            return
        if parent.phase in ('park', 'pre_door') and parent.parked is None:
            if self._collect(parent, sample, after=(parent.closed_g if parent.closed_g is not None
                                                    else parent.owner.intent.observed_g), parking=True):
                parent.parked = segments.Parked(parent.owner, parent.clear[-1]['pose'][3])
                self._event('park_confirmed', parent, samples=tuple(parent.clear))
                parent.clear = []
            elif parent.phase == 'pre_door' or parent.clear:
                return
        if sample is None or self._other_occupants(sample, parent.robot):
            return
        segment, certificate, reason = self._certified(parent, now, sample)
        if segment is not None:
            if self._submit(parent, segment, certificate) is not None:
                return
            reason = 'follow_path_preflight_unavailable'
        if reason != parent.wait_reason:
            parent.wait_reason = reason
            self._event('segment_deferred', parent, reason=reason)

    def tick(self):
        with self.node.lock:
            now = self.node.now()
            if self.parent is not None:
                self._advance(self.parent, now, self._samples(now))

    def heartbeat(self):
        with self.node.lock:
            now = self.node.now()
            ns = round(now * 1_000_000_000)
            if not self._window(now) or ns <= self.last_heartbeat_ns:
                return
            self.last_heartbeat_ns = ns
            self._refresh_permit(now)

    def _refresh_permit(self, now):
        fresh_motion = self.parent is not None and self.parent.monitor_ok and self._samples(now) is not None
        self._publish(now, fresh_motion=fresh_motion)


def install(node, startup, *, safety, config):
    """Attach the H1.1 A0 control seam after the original startup gate is installed."""
    from nav2_msgs.action import FollowPath
    from rclpy.action import ActionClient
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String
    from unique_identifier_msgs.msg import UUID
    from peer_keepout import state_fresh
    from .follow_path_dispatch import StartBodyWitness, make_goal

    raw = config['bound']
    bound = raw if isinstance(raw, PlatformBound) else PlatformBound(**raw)
    if (not isinstance(bound.binding, str) or not bound.binding.strip()
            or not all(finite(x) and x > 0 for x in (bound.body_radius_m, bound.stop_travel_m,
                                                     bound.max_linear_mps, bound.max_angular_radps,
                                                     bound.max_sample_age_s))
            or bound.body_radius_m < RADIUS_M or bound.stop_travel_m >= segments.TRACKING_TUBE_M):
        raise ValueError('H1.1 requires a platform bound within the certified tracking tube')
    publisher = node.create_publisher(String, PERMIT_TOPIC, QoSProfile(
        depth=len(ROBOTS), reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))

    def publish(snapshot):
        publisher.publish(String(data=json.dumps(snapshot, separators=(',', ':'), allow_nan=False)))

    def prepare_send(key, certificate):
        if not clients[key.robot].server_is_ready():
            return None
        goal = make_goal(certificate.local_path, node.get_clock().now().to_msg())
        return goal, UUID(uuid=list(bytes.fromhex(key.uuid)))

    def send(key, payload):
        goal, uuid = payload
        return clients[key.robot].send_goal_async(goal, goal_uuid=uuid)

    if config.get('execution') == 'nav_lease':
        from .exploration_nav_lease import NavLeaseCoordinator
        coordinator = NavLeaseCoordinator(node, startup, safety, bound, publish=publish, peer_fresh=state_fresh,
                                          fresh_dispatch=config.get('fresh_dispatch') is True,
                                          observe=partial(exploration_shadow.observe_routes,
                                                          capture_local_routes=config.get('capture_local_routes') is True),
                                          pocket_exit=config.get('pocket_exit') == 'same_robot_once')
    else:
        clients = {robot: ActionClient(node, FollowPath, f'/{robot}/follow_path') for robot in ROBOTS}
        coordinator = ExplorationCoordinator(node, startup, safety, bound, publish=publish,
                                             prepare_send=prepare_send, send=send,
                                             peer_fresh=state_fresh,
                                             one_bend=config.get('approach') == 'one_bend',
                                             certify=partial(exploration_certificate.certify,
                                                             witness=StartBodyWitness(node, ROBOTS)))
    original_halt = node.halt

    def halt(reason):
        with node.lock:
            try:
                return original_halt(reason)
            finally:
                coordinator.pause(reason)

    node.allocate_common = coordinator.allocate_common
    node.halt = halt
    node._exp03_exploration_coordinator = coordinator
    coordinator.timer = node.create_timer(MONITOR_PERIOD_S, coordinator.tick)
    coordinator.permit_timer = node.create_timer(PERMIT_PERIOD_WALL_S, coordinator.heartbeat,
                                                 clock=Clock(clock_type=ClockType.STEADY_TIME))
    coordinator._event('installed', permit_topic=PERMIT_TOPIC, permit_version=PERMIT_VERSION,
                       bound=asdict(bound))
    return coordinator
