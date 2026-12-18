"""Opt-in one-shot clearance of an interrupted fixed C1 resource lease."""

from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp03 import resource_bootstrap as base
from tools.exp03.resource_leasing import Profile


VERSION = 'exp03-resource-recovery-v1'
RESULT = 'rl_actual_nav2_goal_result'


@dataclass(frozen=True)
class RecoveryProfile:
    leasing: Profile
    regions: dict
    resource: str
    chain_index: int
    parent_goal_id: str
    goal_id: str
    deadline_ns: int


def load_profile(workorder):
    """Validate the opt-in plus the original resource and region contracts."""
    leasing = base.load_profile(workorder)
    regions = base.region.load_regions(workorder)
    spec = workorder.get('resource_recovery')
    if (not isinstance(spec, dict)
            or set(spec) != {'version', 'resource', 'after_goal_id', 'goal_id', 'deadline_g'}
            or spec['version'] != VERSION or not base.finite(spec['deadline_g'])):
        raise ValueError(f'Expected explicit {VERSION} configuration')
    resource, parent, goal_id = (spec[key] for key in ('resource', 'after_goal_id', 'goal_id'))
    if not all(isinstance(value, str) and value for value in (resource, parent, goal_id)):
        raise ValueError('Recovery resource and goal IDs must be nonempty strings')
    enrollment = leasing.by_goal.get(parent)
    if enrollment is None or enrollment[0] != resource or goal_id in leasing.by_goal:
        raise ValueError('Recovery must extend an enrolled goal and remain outside the ordinary lease chains')
    _, chain, leg = enrollment
    if leg != len(leasing.resources[resource].chains[chain]) - 1:
        raise ValueError('Recovery may only extend the final leg of a C1 chain')
    goals = {row.get('goal_id', str(index)): row for index, row in enumerate(workorder['goals'], 1)}
    old, new = goals[parent], goals.get(goal_id)
    if (new is None or new.get('goal_id') != goal_id or new['robot'] != old['robot']
            or 'endpoint_zone' not in new or not old['release_g'] < new['release_g'] <= spec['deadline_g']
            or not spec['deadline_g'] < workorder['end_g']):
        raise ValueError('Recovery needs a later explicit same-robot fixed goal, an endpoint zone and an in-window deadline')
    zone = regions[goal_id].bounds
    if base.region.contains(zone, (old['x'], old['y'])):
        raise ValueError('Recovery endpoint zone must exclude the original nominal target')
    a, b, c, d = leasing.resources[resource].bounds
    xmin, ymin, xmax, ymax = zone
    if math.hypot(max(a-xmax, xmin-c, 0), max(b-ymax, ymin-d, 0)) <= base.RADIUS_M:
        raise ValueError('The entire recovery endpoint zone must leave room for the conservative footprint')
    return RecoveryProfile(leasing, regions, resource, chain, parent, goal_id,
                           round(spec['deadline_g'] * base.fixed.NS))


@dataclass
class RegistryClosedAction(base.Action):
    a0_terminal_ack: bool = False

    @property
    def lifecycle_closed(self):
        return self.a0_terminal_ack and super().lifecycle_closed


class RecoveryDispatch(base.ResourceDispatch):
    def __init__(self, node, startup, goals, record, profile, session):
        self.recovery = profile
        self.session = session
        self.recovery_goal = next(goal for goal in goals if goal.goal_id == profile.goal_id)
        self.recovery_state = 'armed'
        self.last_defer = None
        name, chain, leg = profile.leasing.by_goal[profile.parent_goal_id]
        # Keep the published ordinary chains intact. The optional leg enters
        # one live lease only at the same pre-dispatch reservation boundary.
        leasing = replace(profile.leasing, by_goal={**profile.leasing.by_goal, profile.goal_id: (name, chain, leg+1)})
        super().__init__(node, startup, tuple(goal for goal in goals if goal.goal_id != profile.goal_id),
                         record, profile.regions, leasing)
        self.goals[profile.goal_id] = self.recovery_goal
        if not self.recovery_goal.release_ns <= profile.deadline_ns <= self.last_slot:
            raise ValueError('Recovery release/deadline must fit the original HQ decision slots')
        first = startup.contract['first_decision_ns']
        slot = first + max(0, (self.recovery_goal.release_ns - first + self.period_ns - 1) // self.period_ns) * self.period_ns
        if slot > profile.deadline_ns:
            raise ValueError('No HQ decision slot falls within the declared recovery window')
        self.recovery_event('profile', version=VERSION, release_g=self.recovery_goal.release_ns / base.fixed.NS,
                            deadline_g=profile.deadline_ns / base.fixed.NS)

    def recovery_event(self, kind, **fields):
        self.record('exp03_recovery_' + kind, resource=self.recovery.resource, robot=self.recovery_goal.robot,
                    goal_id=self.recovery.goal_id, original_goal_id=self.recovery.parent_goal_id, **fields)

    def check_recovery(self, lease):
        spec = self.recovery
        if lease is None or lease.chain_index != spec.chain_index or lease.action.goal.goal_id != spec.parent_goal_id:
            return 'original_lease_not_ready', None
        original = lease.action
        if not original.lifecycle_closed:
            return 'original_uuid_or_A0_terminal_unconfirmed', None
        if original.raw_status not in (5, 6):
            return 'original_not_canceled_or_aborted', None
        native = self.node.allocator.robots[lease.robot]
        if native.token != original.token or native.state != 'idle' or lease.robot in self.node.goal_handles:
            return 'original_allocator_or_action_handle_still_owned', None
        if lease.entry is None:
            return 'original_resource_entry_unconfirmed', None
        state = self.fresh()
        if state is None:
            return 'fresh_common_pose_unavailable', None
        sample = self.evidence(lease.resource, lease.robot, state)
        if sample['odom_g'] <= original.terminal_g or sample['peer_sequence'] <= lease.entry['peer_sequence']:
            return 'post_terminal_pose_unavailable', sample
        if sample['occupied_by'] != [lease.robot]:
            return 'owner_not_sole_occupant', sample
        if base.region.contains(spec.regions[spec.goal_id].bounds, original.target):
            return 'original_selected_endpoint_in_recovery_zone', sample
        return None, sample

    def allocate_common(self):
        goal = self.recovery_goal
        planned_ns = self.startup.next_slot - self.period_ns
        offered = False
        with self.node.lock:
            if not self.closed and self.recovery_state == 'armed' and planned_ns >= goal.release_ns:
                self.monitor()
                if not self.closed and self.recovery_state == 'armed':
                    planned_g = planned_ns / base.fixed.NS
                    lease = self.leases.get(self.recovery.resource)
                    if planned_ns > self.recovery.deadline_ns:
                        self.recovery_state = 'expired'
                        self.end_wait(goal, 'recovery_window_expired', planned_g)
                        self.recovery_event('expired', planned_g=planned_g, last_defer=self.last_defer,
                                            lease_id=lease.lease_id if lease else None)
                    else:
                        reason, sample = self.check_recovery(lease)
                        if reason is None:
                            self.pending.insert(0, goal)
                            offered = True
                        elif reason != self.last_defer:
                            self.last_defer = reason
                            self.recovery_event('deferred', reason=reason, planned_g=planned_g, sample=sample,
                                                lease_id=lease.lease_id if lease else None)
        try:
            return super().allocate_common()
        finally:
            if offered and goal in self.pending:
                self.pending.remove(goal)

    def apply(self, goals):
        if self.recovery_goal in goals:
            lease = self.leases[self.recovery.resource]
            reason, sample = self.check_recovery(lease)
            if reason is not None:
                raise RuntimeError(f'Recovery qualification changed in the HQ dispatch transaction: {reason}')
            old = lease.action
            self.recovery_state = 'attempted'
            # Even a rejected reservation counts. Until the new leg really
            # closes and clears, uncertainty leaves the original lease held.
            lease.chain += (self.recovery.goal_id,)
            self.recovery_event('attempted', lease_id=lease.lease_id, original_token=old.token,
                                original_uuid=old.uuid, original_raw_status=old.raw_status,
                                original_terminal_g=old.terminal_g, original_A0_terminal_ack=True,
                                planned_g=(self.startup.next_slot-self.period_ns) / base.fixed.NS, sample=sample)
        proposals, rejected, action = super().apply(goals)
        for goal in goals:
            if goal.goal_id in (self.recovery.parent_goal_id, self.recovery.goal_id) and goal.robot in proposals:
                token = proposals[goal.robot][1]
                key = (goal.robot, token)
                old_action = self.actions[key]
                guarded = RegistryClosedAction(**vars(old_action))
                self.actions[key] = guarded
                guarded.lease.action = guarded
        return proposals, rejected, action

    def observe(self, row):
        kind = row['kind']
        if not self.closed and kind == 'a0_safety_ack' and row['original_kind'] == RESULT:
            action = self.actions.get((row['robot'], row['token']))
            ack = row['safety_ack']
            if (isinstance(action, RegistryClosedAction) and action.raw_status in (4, 5, 6)
                    and action.uuid is not None and action.uuid == row['request_uuid'] == ack['uuid']
                    and ack['session_id'] == self.session and ack['robot'] == int(row['robot'][2:])
                    and ack['token'] == action.token and ack['kind'] == 'result'
                    and ack['ok'] is True and ack.get('event_observed') is True):
                action.a0_terminal_ack = True
        elif (not self.closed and kind == 'exp03_resource_release'
              and row['resource'] == self.recovery.resource and row['goal_id'] == self.recovery.parent_goal_id
              and self.recovery_state == 'armed'):
            self.recovery_state = 'skipped'
            self.end_wait(self.recovery_goal, 'original_released', None)
            self.recovery_event('skipped', reason='original_confirmed_clear', lease_id=row['lease_id'],
                                original_token=row['token'], original_uuid=row['uuid'])
        elif not self.closed and kind == 'allocator_halted':
            self.end_wait(self.recovery_goal, 'allocator_halted', None)
            lease = self.leases.get(self.recovery.resource)
            self.recovery_event('closed', state=self.recovery_state, reason=row['reason'],
                                last_defer=self.last_defer, lease_id=lease.lease_id if lease else None)
        return super().observe(row)


def main():
    workorder = json.loads(Path(os.environ['EXP02_WORKORDER']).read_text())
    profile = load_profile(workorder)
    session = int(os.environ['NET01_SESSION_ID'])
    original = base.fixed.FixedDispatch
    base.fixed.FixedDispatch = lambda node, startup, goals, record: RecoveryDispatch(
        node, startup, goals, record, profile, session)
    try:
        return base.fixed.main()
    finally:
        base.fixed.FixedDispatch = original


if __name__ == '__main__':
    main()
