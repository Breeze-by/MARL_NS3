"""One H1.1 lease for the original, UUID-bound NavigateToPose action."""

from . import exploration_segments as segments
from .exploration_coordinator import ExplorationCoordinator, stationary
from .exploration_fence import PROTECTED
from .resource_leasing import CLEAR_SAMPLES, RADIUS_M, ROBOTS, footprint_gap


class NavLeaseCoordinator(ExplorationCoordinator):
    def __init__(self, node, startup, safety, bound, *, pocket_exit=False, fresh_dispatch=False, **kwargs):
        super().__init__(node, startup, safety, bound, prepare_send=None, send=None, **kwargs)
        self.fresh_dispatch = fresh_dispatch
        self.pocket_exit = pocket_exit
        self.pocket_samples = []
        self.predecessor_uuid = None
        # Keep the original A0 journal, progress guard and allocator callbacks.
        # Observe their outcomes only after the native callback has returned.
        self.original_response = node.goal_response_callback
        self.original_result = node.goal_result_callback
        node.goal_response_callback = self.response
        node.goal_result_callback = self.result

    def _pocket_ready(self, parent, sample, now):
        """Separate evidence for same-robot continuation, never for release."""
        robot = parent.robot
        if (not self.pocket_exit or self.predecessor_uuid is not None or parent.raw_status not in (5, 6)
                or sample is None or min(sample.stamp_pair(robot)) <= parent.closed_g
                or not any(self._touches(box, sample, robot) for box in PROTECTED[1:])
                or any(footprint_gap(box, xy) <= self.bound.body_radius_m - RADIUS_M
                       for box in PROTECTED for xy in (sample.poses[robot][:2], sample.peer_xy[robot]))):
            self.pocket_samples.clear()
            return False
        # The original collector still requires full stopping clearance from
        # the door, peer exclusion, stationarity and distinct paired stamps.
        self._collect(parent, sample, after=parent.closed_g, samples=self.pocket_samples)
        del self.pocket_samples[:-CLEAR_SAMPLES]
        return (len(self.pocket_samples) == CLEAR_SAMPLES
                and all(self._fresh(t, now) for t in self.pocket_samples[-1]['stamps']))

    def _classify(self, intent, now, sample):
        robot = intent.robot
        parent = self.parent
        continuing = parent is not None and parent.robot == robot
        if continuing and not (self._pocket_ready(parent, sample, now)
                               and intent.observed_token == parent.owner.token
                               and self.node.request_uuids.get((robot, parent.owner.token)) == parent.nav_uuid
                               and intent.route_class in ('clear', 'crossing') and intent.route
                               and intent.target != parent.owner.intent.target):
            return 'defer', 'awaiting_lease_clearance'
        needs_lease = (continuing or intent.route_class == 'crossing'
                       or intent.route_class == 'clear' and self._protected_route(intent.route))
        if not needs_lease:
            return super()._classify(intent, now, sample)
        if (self.fresh_dispatch and sample is None and parent is None and self.lease is None
                and self._window(now) and robot not in self.node.goal_handles
                and not self._protected_route((intent.target,))):
            native = self._native(robot, now)
            margin = self.bound.body_radius_m + self.bound.stop_travel_m - RADIUS_M
            if native and stationary(native[1]) and footprint_gap(segments.BOUNDS, native[0][:2]) > margin:
                return 'await_fresh', 'common_sample_unavailable'
        if not self._window(now) or sample is None or not sample.still(robot):
            return 'defer', 'fresh_stationary_start_required'
        if (parent is not None and not continuing) or robot in self.node.goal_handles:
            return 'defer', 'staging_owner_busy'
        if self._other_occupants(sample, robot):
            return 'defer', 'nonowner_protected_occupancy'
        if self._touches(segments.BOUNDS, sample, robot):
            return 'defer', 'original_start_touches_door'
        if self._protected_route((intent.target,)):
            return 'defer', 'target_inside_protected_area'
        return 'stage', None

    def _reserve(self, intent, token, disposition):
        if disposition == 'await_fresh':
            super()._reserve(intent, token, disposition)
            # FixedStartupGate advances next_slot before the F0 callback.
            self.deadline_ns = min(self.startup.next_slot, self.startup.contract['decision_permission_end_ns'])
            self._event('await_fresh', self.parent, deadline_ns=self.deadline_ns)
            self._publish(self.node.now())
            return disposition
        previous = {}
        if self.parent is not None:
            # Called under the original allocation lock, after apply succeeded.
            # Replace ownership without a release or an unleased permit.
            self.predecessor_uuid = self.parent.nav_uuid
            previous = dict(predecessor_lease_id=self.lease.lease_id, predecessor_uuid=self.predecessor_uuid)
            self._event('lease_continued', self.parent, execution='nav_lease', released_to_idle=False,
                        raw_status=self.parent.raw_status, direction=self.parent.owner.intent.direction,
                        pocket_samples=tuple(self.pocket_samples), successor_lease_id=self._lease_id(intent, token),
                        successor_token=token, successor_target=intent.target)
            self.pocket_samples.clear()
        super()._reserve(intent, token, disposition)
        self._acquire(self.parent, **previous)
        return 'navigate_to_pose'

    def _lease_id(self, intent, token):
        return f'{self.session_id}:{segments.RESOURCE}:{intent.robot}:{token}'

    def _acquire(self, parent, **previous):
        intent, token = parent.owner.intent, parent.owner.token
        self.lease = segments.DoorLease(parent.owner, self._lease_id(intent, token))
        parent.phase = 'navigate_to_pose'
        self._event('lease_acquired', parent, execution='nav_lease', direction=intent.direction, **previous)
        self._publish(self.node.now())

    def allocate_common(self):
        # The next fixed decision can run before that same stamp's monitor.
        with self.node.lock:
            if self.parent and self.parent.phase == 'await_fresh':
                self._expire_wait(self.parent, self.node.now())
        return super().allocate_common()

    def _expire_wait(self, parent, now):
        robot, token = parent.robot, parent.owner.token
        state = self.allocator.robots[robot]
        if robot in self.node.goal_handles or (robot, token) in self.node.request_uuids:
            self.node.halt('exp03_h11_unexpected_action_while_waiting')
            return True
        timeout = self.allocator.task_timeout_s
        if (self._window(now) and round(now * 1e9) < self.deadline_ns and not state.cancel_requested
                and (state.state, state.token, state.target, state.uuid) ==
                    ('pending', token, parent.owner.intent.target, None)
                and (timeout is None or now - state.started <= timeout)):
            return False
        parent.stopped = 'unsent_reservation_expired_or_revoked'
        self._end(parent)
        self._publish(now)
        return True

    def _dispatch_waiting(self, parent, now, sample):
        if self._expire_wait(parent, now) or sample is None:
            return
        robot, intent = parent.robot, parent.owner.intent
        if (any(min(sample.stamp_pair(r)) <= intent.observed_g for r in ROBOTS)
                or not sample.still(robot) or self._other_occupants(sample, robot)
                or self._touches(segments.BOUNDS, sample, robot)
                or self._protected_route((intent.target,))
                or not self.node.robot_nav_clients[robot].server_is_ready()
                or not self.allocator.local_goal_valid(robot, *intent.target)):
            return
        # No selector or allocator re-entry. Acquire before the one native
        # guarded submission; motion still needs the accepted matching UUID.
        self._acquire(parent)
        self._event('fresh_dispatch', parent, decision_id=intent.decision_id,
                    delay_sim_s=now-intent.observed_g,
                    source_stamps={r: sample.stamp_pair(r) for r in ROBOTS})
        self.node.send_goal(robot, intent.target, parent.owner.token)

    def _matches(self, robot, token):
        return self.lease and (robot, token) == (self.parent.robot, self.parent.owner.token)

    def response(self, robot, token, future):
        with self.node.lock:
            self.original_response(robot, token, future)
            if not self._matches(robot, token):
                return
            parent = self.parent
            handle = future.result()
            parent.nav_uuid = self.node.request_uuids[robot, token]
            if not handle.accepted:
                parent.closed_g = self.node.now()
                self._event('nav_rejected', parent, execution='nav_lease')
            elif bytes(handle.goal_id.uuid).hex() == parent.nav_uuid and parent.nav_uuid != self.predecessor_uuid:
                parent.accepted_g = self.node.now()
                self._event('nav_accepted', parent, execution='nav_lease')
            else:
                self.node.halt('exp03_h11_accepted_uuid_mismatch')

    def result(self, robot, token, result):
        with self.node.lock:
            self.original_result(robot, token, result)
            if not self._matches(robot, token):
                return
            parent = self.parent
            if (parent.accepted_g is None or self.node.request_uuids[robot, token] != parent.nav_uuid
                    or result.status not in (4, 5, 6)):
                self.node.halt('exp03_h11_unverified_nav_terminal')
                return
            parent.closed_g, parent.raw_status = self.node.now(), result.status
            self._event('nav_terminal', parent, execution='nav_lease', raw_status=result.status)
            self._publish(parent.closed_g)

    def _motion_allowed(self, parent, now, sample):
        state = self.allocator.robots[parent.robot]
        timeout = self.allocator.task_timeout_s
        return (parent.accepted_g is not None and parent.closed_g is None and self._window(now)
                and (state.state, state.token, state.uuid, state.target) ==
                    ('active', parent.owner.token, parent.nav_uuid, parent.owner.intent.target)
                and self.node.request_uuids.get((parent.robot, state.token)) == state.uuid
                and (timeout is None or now - state.started <= timeout)
                and not state.cancel_requested and sample is not None
                and not self._other_occupants(sample, parent.robot))

    def _refresh_permit(self, now):
        parent = self.parent
        allowed = parent and self._motion_allowed(parent, now, self._samples(now))
        self._publish(now, nav_uuid=parent.nav_uuid if allowed else None)

    def _advance(self, parent, now, sample):
        if parent.phase == 'await_fresh':
            self._dispatch_waiting(parent, now, sample)
            return
        robot = parent.robot
        state = self.allocator.robots[robot]
        if parent.closed_g is None:
            if not self._window(now) and parent.stopped is None:
                self._stop(parent, 'window_closed')
            # A native pre-send failure (e.g. invalid local goal) ends the
            # reservation without ever producing a ROS action or UUID.
            if (state.state == 'idle' and state.token == parent.owner.token
                    and (robot, state.token) not in self.node.request_uuids):
                parent.closed_g = now
                self._event('nav_not_submitted', parent, execution='nav_lease', reason=state.last_status)
            elif self._motion_allowed(parent, now, sample) and parent.entry_g is None:
                x0, y0, x1, y1 = segments.BOUNDS
                if all(x0 < xy[0] < x1 and y0 <= xy[1] <= y1
                       for xy in (sample.poses[robot], sample.peer_xy[robot])):
                    parent.entry_g = now
                    self._event('door_entry', parent, execution='nav_lease', pose=sample.poses[robot],
                                peer_pose_g=sample.peer_g[robot])
            return
        if self.pocket_exit:
            self._pocket_ready(parent, sample, now)
        if sample is None or any(self._touches(box, sample, robot) for box in PROTECTED):
            parent.clear.clear()
            return
        if not self._collect(parent, sample, after=parent.closed_g):
            return
        direction = parent.owner.intent.direction
        crossed = (parent.raw_status == 4 and parent.entry_g is not None and direction != 0
                   and all(direction * (xy[1] - segments.CENTER[1]) > 0
                           for row in parent.clear for xy in (row['pose'], row['peer_xy'])))
        self._event('lease_released', parent, execution='nav_lease', clear_samples=tuple(parent.clear),
                    raw_status=parent.raw_status, child_closed_g=parent.closed_g, direction=direction,
                    entry_g=parent.entry_g, crossed=crossed)
        self.lease = self.parent = None
        self.predecessor_uuid = None
        self._publish(now)
