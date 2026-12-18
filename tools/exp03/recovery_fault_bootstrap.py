"""S07 fixture only: request one original-UUID cancel while its C1 owner occupies the gate."""

from dataclasses import dataclass
import json
import os
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp03 import recovery_bootstrap as recovery


VERSION = 'exp03-recovery-cancel-v1'
CONDITION = 'exp03_fixture_cancel_requested'
PREFIX = 'exp03_recovery_fault_'
NS = recovery.base.fixed.NS


@dataclass(frozen=True)
class FaultProfile:
    recovery: recovery.RecoveryProfile
    trigger_ns: int
    deadline_ns: int


def load_profile(workorder):
    parent = recovery.load_profile(workorder)
    spec = workorder.get('resource_recovery_fault')
    if (not isinstance(spec, dict) or set(spec) != {'version', 'resource', 'goal_id', 'trigger_g', 'deadline_g'}
            or spec['version'] != VERSION or parent.resource != 'intersection'
            or spec['resource'] != parent.resource or spec['goal_id'] != parent.parent_goal_id
            or not all(recovery.base.finite(spec[key]) for key in ('trigger_g', 'deadline_g'))
            or not 70 <= spec['trigger_g'] <= spec['deadline_g'] <= 71):
        raise ValueError(f'{VERSION} requires the original intersection goal and a G70–G71 trigger window')
    if parent.leasing.resources[parent.resource].bounds != (-.30, -.30, .30, .30):
        raise ValueError('The fault entry binds the S07 intersection bounds')
    goals = {row.get('goal_id', str(index)): row for index, row in enumerate(workorder['goals'], 1)}
    hold = workorder.get('motion_holds', {})
    holds = hold.get('holds', [])
    if (hold.get('version') != 'exp02-motion-hold-v1' or hold.get('robots') != ['tb1'] or len(holds) != 1
            or goals[parent.parent_goal_id]['robot'] != 'tb1' or goals[parent.goal_id]['release_g'] <= spec['deadline_g']):
        raise ValueError('The fault entry needs the original tb1 delay and a later recovery goal')
    expected = dict(robot='tb1', goal_id=parent.parent_goal_id, resource=parent.resource, start_g=59.5, release_g=69.)
    if any(holds[0].get(key) != value for key, value in expected.items()):
        raise ValueError('The fault entry requires the unchanged tb1 G59.5–69.0 hold')
    return FaultProfile(parent, round(spec['trigger_g'] * NS), round(spec['deadline_g'] * NS))


class RecoveryFaultDispatch(recovery.RecoveryDispatch):
    def __init__(self, node, startup, goals, record, profile, session):
        from action_msgs.msg import GoalStatus
        from std_msgs.msg import String

        self.fault_profile = profile
        self.fault_state = 'armed'
        self.fault_last = None
        self.fault_identity = None
        self.a0_admission = {}
        self.a0_fault_seen = False
        self.executing_status = GoalStatus.STATUS_EXECUTING
        super().__init__(node, startup, goals, record, profile.recovery, session)
        self.fault_subscription = node.create_subscription(String, '/net01/guard_fault', self.guard_fault, 10)
        self.fault_event('profile', version=VERSION, trigger_g=profile.trigger_ns / NS,
                         deadline_g=profile.deadline_ns / NS)

    def fault_event(self, kind, **fields):
        self.record(PREFIX + kind, resource=self.recovery.resource, robot=self.recovery_goal.robot,
                    goal_id=self.recovery.parent_goal_id, intentional_fixture_perturbation=True, **fields)

    def guard_fault(self, message):
        if json.loads(message.data).get('session_id') == self.session:
            with self.node.lock:
                self.a0_fault_seen = True

    def observe(self, row):
        kind = row['kind']
        if not self.closed and kind == 'a0_safety_ack':
            token, robot, uuid = row['token'], row['robot'], row['request_uuid']
            action = self.actions.get((robot, token))
            ack = row['safety_ack']
            if (action is not None and action.goal.goal_id == self.recovery.parent_goal_id and action.uuid == uuid
                    and ack['session_id'] == self.session and ack['robot'] == int(robot[2:])
                    and ack['token'] == token and ack['uuid'] == uuid and ack['ok'] is True
                    and not row['not_dispatched']):
                role = ack['kind']
                if ((role == 'request' and row['original_kind'] == 'rl_actual_nav2_goal_request'
                     and ack.get('registered') is True)
                        or (role == 'response' and row['original_kind'] == 'rl_actual_nav2_goal_response'
                            and ack.get('event_observed') is True)):
                    self.a0_admission[role] = (robot, token, uuid)
        elif not self.closed and kind == 'allocator_halted' and self.fault_state == 'armed':
            self.fault_state = 'missed'
            self.fault_event('missed', reason='allocator_halted', last_ineligible=self.fault_last,
                             halt_reason=row['reason'])
        result = super().observe(row)
        if (kind == 'goal_terminal' and self.fault_identity is not None
                and (row['robot'], row['token'], row['uuid']) == self.fault_identity):
            action = self.actions[(row['robot'], row['token'])]
            self.fault_event('original_terminal', token=action.token, uuid=action.uuid,
                             raw_status=action.raw_status, terminal=action.terminal,
                             a0_terminal_ack=action.a0_terminal_ack)
        return result

    def check_fault(self, lease):
        if self.a0_fault_seen:
            return 'A0_guard_fault_seen', None
        if (lease is None or lease.chain_index != self.recovery.chain_index
                or lease.action.goal.goal_id != self.recovery.parent_goal_id):
            return 'original_lease_not_active', None
        action, robot = lease.action, lease.robot
        native = self.node.allocator.robots[robot]
        if (action.accepted_g is None or action.raw_status is not None or action.terminal is not None
                or native.state != 'active' or native.token != action.token or native.uuid != action.uuid
                or native.cancel_requested):
            return 'original_UUID_not_active_or_already_canceling', None
        identity = (robot, action.token, action.uuid)
        if any(self.a0_admission.get(role) != identity for role in ('request', 'response')):
            return 'A0_original_admission_unconfirmed', None
        handle = self.node.goal_handles.get(robot)
        if (handle is None or not handle.accepted or handle.status != self.executing_status
                or bytes(handle.goal_id.uuid).hex() != action.uuid):
            return 'original_executing_handle_unconfirmed', None
        state = self.fresh()
        if state is None:
            return 'fresh_common_pose_unavailable', None
        sample = self.evidence(lease.resource, robot, state)
        if lease.entry is None or sample['odom_g'] <= 69. or sample['occupied_by'] != [robot]:
            return 'post_hold_sole_occupancy_unconfirmed', sample
        return None, sample

    def monitor(self):
        with self.node.lock:
            super().monitor()
            if self.closed or self.node.allocator.halted or self.fault_state != 'armed':
                return
            now_ns = self.node.get_clock().now().nanoseconds
            if now_ns < self.fault_profile.trigger_ns:
                return
            if now_ns > self.fault_profile.deadline_ns:
                self.fault_state = 'missed'
                self.fault_event('missed', reason='eligibility_window_elapsed', last_ineligible=self.fault_last)
                return
            lease = self.leases.get(self.recovery.resource)
            reason, sample = self.check_fault(lease)
            if reason is not None:
                self.fault_last = dict(reason=reason, sample=sample)
                return
            action, robot = lease.action, lease.robot
            self.fault_state = 'requested'
            self.fault_identity = (robot, action.token, action.uuid)
            state = self.node.allocator.robots[robot]
            state.cancel_requested = True
            state.condition = CONDITION
            self.fault_event('cancel_requested', lease_id=lease.lease_id, token=action.token, uuid=action.uuid,
                             sample=sample, original_accepted_g=action.accepted_g, original_A0_admitted=True,
                             original_handle_status=self.executing_status, condition=CONDITION)
            self.node.dispatch_requested_cancels()


def main():
    workorder = json.loads(Path(os.environ['EXP02_WORKORDER']).read_text())
    profile = load_profile(workorder)
    session = int(os.environ['NET01_SESSION_ID'])
    fixed = recovery.base.fixed
    original = fixed.FixedDispatch
    fixed.FixedDispatch = lambda node, startup, goals, record: RecoveryFaultDispatch(
        node, startup, goals, record, profile, session)
    try:
        return fixed.main()
    finally:
        fixed.FixedDispatch = original


if __name__ == '__main__':
    main()
