"""Opt-in fixed-fixture C1 HQ entry over the original EXP-02 A0 stack."""

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp02 import fixed_goal_bootstrap as fixed
from tools.exp02 import region_goal_bootstrap as region
from tools.exp03.resource_leasing import (
    CLEAR_SAMPLES, FRAME, MAX_CLEAR_GAP_S, MAX_POSE_AGE_S, MONITOR_PERIOD_S,
    NAV_RADIUS_M, POSITION_MARGIN_M, PROFILE, RADIUS_M, ROBOTS,
    finite, footprint_gap, load_profile, swept_path_touches,
)


PEER_TIME_CONTRACT = 'peer-e2e-time-sim-business-v1'
PEER_ODOM_RECEIPT_CLOCK = 'ros-sim-v1'


@dataclass
class Lease:
    resource: str
    chain_index: int
    chain: tuple
    robot: str
    occupied_at_grant: bool
    action: 'Action | None' = None
    leg: int = 0
    entry: dict | None = None
    clear: list = field(default_factory=list)

    @property
    def lease_id(self):
        return f'{self.resource}:{self.chain_index + 1}'


@dataclass
class Action:
    goal: fixed.FixedGoal
    target: tuple
    token: int
    lease: Lease | None
    uuid: str | None = None
    safety_registered: bool = False
    nav_response_ok: bool = False
    hq_accepted: bool = False
    accepted_g: float | None = None
    raw_status: int | None = None
    terminal: str | None = None
    terminal_g: float | None = None
    path: dict | None = None

    @property
    def lifecycle_closed(self):
        return (self.accepted_g is not None and self.raw_status in (4, 5, 6)
                and self.terminal is not None)


class ResourceDispatch(region.RegionDispatch):
    def __init__(self, node, startup, goals, record, regions, profile):
        from peer_keepout import state_fresh

        super().__init__(node, startup, goals, record, regions)
        self.profile = profile
        self.goals = {goal.goal_id: goal for goal in goals}
        self.state_fresh = state_fresh
        self.leases = {}
        self.next_chain = dict.fromkeys(profile.resources, 0)
        self.actions = {}
        self.waiting = {}
        self.sequence = None
        self.closed = False
        # The external A0 wrapper is preserved. When it wraps this method in
        # construction or is already installed, native admission still runs.
        node.record = self.observe_after(node.record)
        node.allocator.emit = self.observe_after(node.allocator.emit)
        self.timer = node.create_timer(MONITOR_PERIOD_S, self.monitor)
        self.event('profile', version=PROFILE, frame=FRAME,
                   resources={name: dict(bounds=resource.bounds, goal_chains=resource.chains)
                              for name, resource in profile.resources.items()},
                   nav_radius_m=NAV_RADIUS_M, positioning_margin_m=POSITION_MARGIN_M,
                   conservative_radius_m=RADIUS_M, monitor_period_sim_s=MONITOR_PERIOD_S,
                   max_pose_age_sim_s=MAX_POSE_AGE_S, max_clear_gap_sim_s=MAX_CLEAR_GAP_S,
                   required_clear_samples=CLEAR_SAMPLES, source='/peer_keepout_state',
                   peer_time_contract=PEER_TIME_CONTRACT, odom_receipt_clock_basis=PEER_ODOM_RECEIPT_CLOCK)

    def event(self, kind, **data):
        self.record('exp03_resource_' + kind, **data)

    def lease_event(self, kind, lease, **data):
        action = lease.action
        self.event(kind, resource=lease.resource, lease_id=lease.lease_id, robot=lease.robot,
                   goal_id=action.goal.goal_id, token=action.token, uuid=action.uuid,
                   chain_index=lease.chain_index, goal_chain=lease.chain, leg=lease.leg, **data)

    def observe_after(self, original):
        def record(row):
            result = original(row)
            with self.node.lock:
                self.observe(row)
            return result
        return record

    def fresh(self):
        state, now = self.node.peer_keepout_state, self.node.now()
        if (state is None or state.get('time_contract') != PEER_TIME_CONTRACT
                or state.get('odom_receipt_clock_basis') != PEER_ODOM_RECEIPT_CLOCK
                or not self.state_fresh(state, now) or not 0 <= now - state['generated_sim'] <= MAX_POSE_AGE_S
                or any(not 0 <= now - state['odom_stamps'][r] <= MAX_POSE_AGE_S
                       or len(state['poses'][r]) != 2 or not all(map(finite, state['poses'][r]))
                       for r in ROBOTS)):
            return None
        return state

    def evidence(self, resource, robot, state):
        box = self.profile.resources[resource].bounds
        xy = state['poses'][robot]
        return dict(peer_sequence=state['sequence'], generated_g=state['generated_sim'],
                    odom_g=state['odom_stamps'][robot], correction_g=state['correction_stamps'][robot],
                    xy=xy, footprint_gap_m=footprint_gap(box, xy),
                    occupied_by=[r for r in ROBOTS if footprint_gap(box, state['poses'][r]) <= 0])

    def monitor(self):
        with self.node.lock:
            if self.closed or not self.leases:
                return
            state = self.fresh()
            if state is None:
                for lease in self.leases.values():
                    lease.clear.clear()
                return
            seq = state['sequence']
            if self.sequence is not None and seq <= self.sequence:
                return
            self.sequence = seq
            for lease in tuple(self.leases.values()):
                action = lease.action
                sample = self.evidence(lease.resource, lease.robot, state)
                intruders = set(sample['occupied_by']) - {lease.robot}
                if intruders:
                    self.lease_event('violation', lease, reason='nonowner_estimated_footprint_in_resource',
                                     robots=sorted(intruders), sample=sample)
                    self.node.halt('exp03_resource_nonowner_occupancy')
                    return
                if (lease.entry is None and action.accepted_g is not None
                        and sample['odom_g'] >= action.accepted_g and sample['footprint_gap_m'] <= 0):
                    lease.entry = sample
                    self.lease_event('entry', lease, sample=sample,
                                     basis=('occupied_at_grant' if lease.occupied_at_grant
                                            else 'first_observed_occupied_after_clear_grant'))
                if (lease.entry is None or lease.leg != len(lease.chain) - 1 or not action.lifecycle_closed
                        or sample['odom_g'] <= max(action.terminal_g, lease.entry['odom_g'])
                        or sample['occupied_by']):
                    lease.clear.clear()
                    continue
                if lease.clear:
                    prev = lease.clear[-1]
                    if (seq != prev['peer_sequence'] + 1
                            or not 0 < sample['odom_g'] - prev['odom_g'] <= MAX_CLEAR_GAP_S):
                        lease.clear.clear()
                lease.clear.append(sample)
                self.lease_event('clear', lease, sample=sample, clear_count=len(lease.clear))
                if len(lease.clear) == CLEAR_SAMPLES:
                    self.lease_event('release', lease, reason='terminal_and_consecutive_clear_after_entry',
                                     terminal=action.terminal, terminal_g=action.terminal_g,
                                     entry=lease.entry, clear_samples=lease.clear)
                    del self.leases[lease.resource]
                    self.next_chain[lease.resource] += 1

    def waiting_for(self, goal, planned_g, reason, resource=None, lease=None, **details):
        key = (reason, resource, lease.lease_id if lease else None,
               lease.action.goal.goal_id if lease else None)
        previous = self.waiting.get(goal.goal_id)
        if previous is not None and previous[0] == key:
            return
        self.end_wait(goal, 'blocker_changed', planned_g)
        fields = dict(resource=resource, lease_id=key[2], holder=lease.robot if lease else None,
                      holder_goal_id=key[3], holder_token=lease.action.token if lease else None,
                      holder_uuid=lease.action.uuid if lease else None)
        self.waiting[goal.goal_id] = (key, fields)
        self.event('wait', **goal.fields(), **fields, planned_g=planned_g,
                   token=None, uuid=None, reason=reason, **details)

    def end_wait(self, goal, reason, planned_g):
        previous = self.waiting.pop(goal.goal_id, None)
        if previous:
            self.event('wait_end', **goal.fields(), **previous[1], planned_g=planned_g,
                       reason=reason, previous_reason=previous[0][0], token=None, uuid=None)

    def approaches(self, goal, pose):
        endpoint = self.regions.get(goal.goal_id)
        if endpoint is None:
            return ((pose, goal.target),)
        xmin, ymin, xmax, ymax = endpoint.bounds
        # Enclose the union of every permitted replacement segment by the
        # start-to-zone bounding box for unenrolled safety checks.
        return tuple((pose, corner) for corner in ((xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)))

    def eligibility(self, goal, state, planned_g):
        enrollment = self.profile.by_goal.get(goal.goal_id)
        name, chain, leg = enrollment or (None, None, None)
        owner = self.leases.get(name)

        def wait(reason, resource=name, lease=owner, **fields):
            self.waiting_for(goal, planned_g, reason, resource, lease, **fields)
            return False

        if enrollment:
            if owner and (owner.chain_index != chain or owner.robot != goal.robot):
                return wait('resource_held')
            if chain != self.next_chain[name]:
                next_goal_id = self.profile.resources[name].chains[self.next_chain[name]][0]
                return wait('prior_chain_not_closed', priority_goal_id=next_goal_id)
            if owner and (leg != owner.leg + 1 or not owner.action.lifecycle_closed):
                return wait('prior_leg_not_closed')
            if owner is None and leg != 0:
                return wait('prior_leg_not_dispatched')
        if state is None:
            return wait('common_pose_unknown')
        pose = state['poses'][goal.robot]
        approaches = self.approaches(goal, pose)
        for resource, spec in self.profile.resources.items():
            if resource == name:
                continue
            # The axis-aligned envelope contains every start-to-zone segment.
            xs, ys = zip(*(point for path in approaches for point in path))
            if len(approaches) == 1:
                may_touch = swept_path_touches(spec.bounds, approaches[0])
            else:
                a, b, c, d = spec.bounds
                may_touch = (min(xs) <= c + RADIUS_M and max(xs) >= a - RADIUS_M
                             and min(ys) <= d + RADIUS_M and max(ys) >= b - RADIUS_M)
            if may_touch:
                return wait('unenrolled_approach_may_touch_resource', resource, self.leases.get(resource))
        if not enrollment:
            return True
        sample = self.evidence(name, goal.robot, state)
        occupants = set(sample['occupied_by']) - {goal.robot}
        if occupants:
            return wait('resource_occupied_by_nonowner', sample=sample)
        for robot, native in self.node.allocator.robots.items():
            if robot == goal.robot or native.state == 'idle':
                continue
            peer = self.actions.get((robot, native.token))
            peer_path = peer.path if peer else None
            if (not peer_path or self.node.now() - peer_path['plan_g'] > 2.
                    or name in peer_path['touched_resources']):
                return wait('nonowner_active_path_unknown_or_conflicting', active_robot=robot)
        return True

    def allocate_common(self):
        # The HQ has one ROS executor. Mask only the current candidate list;
        # the original FixedDispatch still owns ticks, budgets, batched native
        # reservation, cancellations, startup slots and the original send.
        planned_ns = self.startup.next_slot - self.period_ns
        planned_g = planned_ns / fixed.NS
        pending = self.pending
        with self.node.lock:
            self.monitor()
            state = self.fresh()
            robots = self.node.allocator.robots
            if not self.closed:
                deferred, first_due = set(), {}
                for goal in pending:
                    if goal.release_ns > planned_ns or robots[goal.robot].state != 'idle':
                        continue
                    first = first_due.setdefault(goal.robot, goal)
                    if first.goal_id in deferred:
                        deferred.add(goal.goal_id)
                    elif first is goal and not self.eligibility(goal, state, planned_g):
                        deferred.add(goal.goal_id)
                self.pending = [goal for goal in pending if goal.goal_id not in deferred]
        try:
            return super().allocate_common()
        finally:
            # During the original out-of-lock sends, excluded tasks remain
            # pending in C1, even if the original action path raises.
            if self.pending is not pending:
                remaining = {goal.goal_id for goal in self.pending} | deferred
                self.pending = [goal for goal in pending if goal.goal_id in remaining]

    def apply(self, goals):
        proposals, rejected, action = super().apply(goals)
        planned_g = (self.startup.next_slot - self.period_ns) / fixed.NS
        for goal in goals:
            reservation = proposals.get(goal.robot)
            self.end_wait(goal, 'native_reservation' if reservation else 'allocator_rejected', planned_g)
            enrollment = self.profile.by_goal.get(goal.goal_id)
            if reservation is None:
                if enrollment:
                    name, chain, leg = enrollment
                    # Statically rejected first legs do not silently skip a
                    # preregistered chain. A rejected continuation retains it.
                    self.event('reservation_rejected', **goal.fields(), resource=name, chain_index=chain,
                               leg=leg, planned_g=planned_g, reason=rejected.get(goal.robot))
                continue
            target, token = reservation
            entry = owner = None
            extending = False
            if enrollment:
                name, chain, leg = enrollment
                entry = self.evidence(name, goal.robot, self.node.peer_keepout_state)
                owner = self.leases.get(name)
                extending = owner is not None
                if owner is None:
                    owner = Lease(name, chain, self.profile.resources[name].chains[chain], goal.robot,
                                  entry['footprint_gap_m'] <= 0)
                    self.leases[name] = owner
            native = Action(goal, target, token, owner)
            self.actions[(goal.robot, token)] = native
            if owner:
                owner.leg, owner.action = leg, native
                owner.clear.clear()
                route = (entry['xy'], target)
                self.lease_event('continue' if extending else 'grant', owner, planned_g=planned_g,
                                 requested_target=target, sample=entry, approach=route,
                                 approach_intersects=swept_path_touches(self.profile.resources[name].bounds, route))
                for goal_id, (key, _) in tuple(self.waiting.items()):
                    waiting = self.goals[goal_id]
                    if key[1] == name and waiting.robot != owner.robot:
                        self.waiting_for(waiting, planned_g, 'resource_held', name, owner)
        return proposals, rejected, action

    def observe(self, row):
        kind = row['kind']
        if kind == 'allocator_halted' and not self.closed:
            self.closed = True
            self.timer.cancel()
            for goal in self.pending:
                self.end_wait(goal, 'allocator_halted', None)
            for lease in self.leases.values():
                self.lease_event('retained', lease, reason='stop_with_unreleased_lease',
                                 entry=lease.entry, terminal=lease.action.terminal)
            self.event('closed', reason=row['reason'], retained_leases=[lease.lease_id for lease in self.leases.values()],
                       pending_goal_ids=[goal.goal_id for goal in self.pending])
            return
        if self.closed:
            return
        if kind == 'gz01_peer_state_received':
            self.monitor()
            return
        token = row.get('owner_token') if kind == 'exp02_nav2_plan' else row.get('token')
        action = self.actions.get((row.get('robot'), token))
        if action is None:
            return
        if kind == 'rl_actual_nav2_goal_request':
            action.uuid = row['request_uuid']
        elif kind == 'a0_safety_ack' and row['original_kind'] == 'rl_actual_nav2_goal_request':
            action.safety_registered = (action.uuid == row['request_uuid'] and not row['not_dispatched']
                                        and row['safety_ack'].get('registered') is True)
        elif kind == 'rl_actual_nav2_goal_response':
            action.nav_response_ok = action.uuid == row['request_uuid'] == row['accepted_uuid'] and row['accepted']
        elif kind == 'goal_accepted':
            action.hq_accepted = action.uuid == row['uuid']
        elif kind == 'rl_actual_nav2_goal_result' and row['request_uuid'] == action.uuid:
            action.raw_status = row['raw_status']
        elif kind == 'goal_terminal' and (row['uuid'] == action.uuid
                                          or (row['uuid'] is None and action.accepted_g is None)):
            action.terminal, action.terminal_g = row['status'], self.node.now()
            if action.lease:
                lease = action.lease
                lease.clear.clear()
                state = self.fresh()
                self.lease_event('retained', lease, terminal=action.terminal, raw_status=action.raw_status,
                                 reason=('awaiting_post_terminal_clear' if action.lifecycle_closed and lease.leg == len(lease.chain) - 1
                                         else 'intermediate_leg_terminal' if action.lifecycle_closed
                                         else 'unverified_native_lifecycle'),
                                 sample=self.evidence(lease.resource, lease.robot, state) if state else None)
        elif kind == 'exp02_nav2_plan':
            self.observe_path(action, row)
        if (action.accepted_g is None and action.safety_registered and action.nav_response_ok
                and action.hq_accepted):
            action.accepted_g = self.node.now()
            if action.lease:
                self.lease_event('bind', action.lease, accepted_g=action.accepted_g,
                                 action='/'+action.goal.robot+'/navigate_to_pose', a0_registered=True)

    def observe_path(self, action, row):
        from rclpy.time import Time
        from tf2_ros import TransformException

        if (action.uuid is None or row['associated_request_uuid'] != action.uuid or action.terminal is not None
                or not 0 <= self.node.now() - row['plan_g'] <= 2.):
            return
        robot = action.goal.robot
        try:
            transform = self.node.tf[robot].lookup_transform(
                FRAME, row['frame'], Time(nanoseconds=round(row['plan_g'] * fixed.NS))).transform
        except TransformException:
            return
        q, t = transform.rotation, transform.translation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        common = [(t.x+c*x-s*y, t.y+s*x+c*y) for x, y in row['points']]
        if not common or not all(all(map(finite, point)) for point in common):
            return
        touched = [name for name, resource in self.profile.resources.items()
                   if swept_path_touches(resource.bounds, common)]
        expected = action.lease.resource if action.lease else None
        contradiction = [name for name in touched if name != expected]
        path = dict(plan_g=row['plan_g'], source=row['source'], source_frame=row['frame'], frame=FRAME,
                    endpoint_error_m=row['endpoint_error_m'], points=len(common),
                    first_xy=common[0], last_xy=common[-1], touched_resources=touched,
                    expected_resource=expected, expected_resource_touched=expected in touched,
                    association=row['association'])
        previous, action.path = action.path, path
        if previous is None or previous['touched_resources'] != touched:
            self.event('path', resource=expected, lease_id=action.lease.lease_id if action.lease else None,
                       robot=robot, goal_id=action.goal.goal_id, token=action.token, uuid=action.uuid, **path)
        if contradiction:
            self.event('violation', resource=contradiction[0], lease_id=None, robot=robot,
                       goal_id=action.goal.goal_id, token=action.token, uuid=action.uuid,
                       reason='observed_plan_may_touch_unleased_resource', **path)
            self.node.halt('exp03_resource_unleased_path')


def main():
    workorder = json.loads(Path(os.environ['EXP02_WORKORDER']).read_text())
    profile = load_profile(workorder)
    regions = region.load_regions(workorder)
    original = fixed.FixedDispatch
    fixed.FixedDispatch = lambda node, startup, goals, record: ResourceDispatch(
        node, startup, goals, record, regions, profile)
    try:
        return fixed.main()
    finally:
        fixed.FixedDispatch = original


if __name__ == '__main__':
    main()
