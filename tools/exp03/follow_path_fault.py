"""Optional S01 simulation fixture for a one-shot FollowPath interruption.

Pose withdrawal changes only this dispatcher's view of the common pose cache.
The normal ROS inputs, independent observer, R guardian and physical leases
continue to use their original sources and lifecycles.
"""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp03 import follow_path_dispatch as parent


VERSION = 'exp03-follow-path-fault-v1'
PREFIX = 'exp03_follow_path_fault_'
TRACK_CANCEL = 'exp03_follow_path_tracking_cancel_requested'
NS = parent.base.fixed.NS
MIN_PROGRESS_M = .05


@dataclass(frozen=True)
class Profile:
    mode: str
    resource: str
    goal_id: str
    trigger_ns: int
    deadline_ns: int
    duration_ns: int


def load_profile(workorder):
    """Preflight a bound fault against the original first S01 lease chain."""
    base = parent.load_profile(workorder)
    spec = workorder.get('follow_path_fault')
    required = {'version', 'mode', 'resource', 'goal_id', 'trigger_g', 'deadline_g'}
    if (not isinstance(spec, dict) or not required.issubset(spec) or spec['version'] != VERSION
            or spec['mode'] not in ('cancel', 'pose_loss') or spec['resource'] != 'intersection'
            or spec['goal_id'] != base.leasing.resources['intersection'].chains[0][0]
            or not all(parent.base.finite(spec[key]) for key in ('trigger_g', 'deadline_g'))):
        raise ValueError(f'{VERSION} requires one fault on the first direct S01 crossing')
    keys = required | ({'duration_sim_s'} if spec['mode'] == 'pose_loss' else set())
    if set(spec) != keys:
        raise ValueError('Only pose_loss declares duration_sim_s')
    duration = spec.get('duration_sim_s', 0.)
    if spec['mode'] == 'pose_loss' and (
            not parent.base.finite(duration) or not parent.MAX_TRACKING_GAP_S + .20 <= duration <= 1.50):
        raise ValueError('Pose withdrawal duration must outlast the original tracking deadline and be at most 1.50 s')
    start, end = spec['trigger_g'], spec['deadline_g']
    if not 55 <= start < end < workorder['end_g'] or start + duration > end:
        raise ValueError('The complete fault must fit its declared window between G55 and the workorder end')
    return Profile(spec['mode'], spec['resource'], spec['goal_id'], round(start * NS), round(end * NS),
                   round(duration * NS))


class FaultDispatch(parent.FollowPathDispatch):
    def __init__(self, node, startup, goals, record, profile, fault):
        from action_msgs.msg import GoalStatus

        self.fault = fault
        self.fault_robot = next(goal.robot for goal in goals if goal.goal_id == fault.goal_id)
        self.executing = GoalStatus.STATUS_EXECUTING
        self.fault_outcome = 'armed'
        self.last_ineligible = None
        self.identity = None
        self.withdraw_until_ns = None
        self.terminal_ack = False
        super().__init__(node, startup, goals, record, profile)
        self.fault_event('profile', version=VERSION, duration_sim_s=fault.duration_ns / NS,
                         min_forward_progress_m=MIN_PROGRESS_M,
                         source='original /peer_keepout_state and original HQ odometry+TF')

    def fault_event(self, kind, **fields):
        self.record(PREFIX + kind, mode=self.fault.mode, resource=self.fault.resource, robot=self.fault_robot,
                    goal_id=self.fault.goal_id, intentional_simulation_injection=True,
                    permitted_g=[self.fault.trigger_ns / NS, self.fault.deadline_ns / NS], **fields)

    def fresh(self):
        if self.withdraw_until_ns is not None and self.node.get_clock().now().nanoseconds < self.withdraw_until_ns:
            return None
        return super().fresh()

    def check_trigger(self, lease, now):
        if (lease is None or lease.chain_index != 0 or lease.action.goal.goal_id != self.fault.goal_id
                or lease.robot != self.fault_robot or lease.entry is None or lease.occupied_at_grant):
            return 'normal_owner_entry_not_observed', None
        action, robot = lease.action, lease.robot
        native = self.node.allocator.robots[robot]
        handle = self.node.goal_handles.get(robot)
        tracking = self.tracking.get((robot, action.token))
        if (tracking is None or not tracking.armed or not tracking.a0_response or not action.safety_registered
                or action.accepted_g is None or action.raw_status is not None or action.terminal is not None
                or native.state != 'active' or native.token != action.token or native.uuid != action.uuid
                or native.cancel_requested or handle is None or not handle.accepted or handle.status != self.executing
                or bytes(handle.goal_id.uuid).hex() != action.uuid):
            return 'original_accepted_executing_UUID_unconfirmed', None
        state = super().fresh()
        if (state is None or tracking.stale_since is not None or tracking.sequence != state['sequence']
                or native.pose is None or not 0 <= now - native.stamp <= parent.base.MAX_POSE_AGE_S):
            return 'normal_coordinate_inputs_not_current', None
        sample = self.evidence(lease.resource, robot, state)
        if (sample['occupied_by'] != [robot] or sample['peer_sequence'] <= lease.entry['peer_sequence']
                or sample['odom_g'] <= lease.entry['odom_g'] or native.stamp <= lease.entry['odom_g']
                or math.dist(native.pose[:2], sample['xy']) > parent.base.POSITION_MARGIN_M):
            return 'sole_occupancy_or_new_normal_pose_unconfirmed', None
        axis = self.segments[action.goal.goal_id].axis
        progress = sample['xy'][axis] - lease.entry['xy'][axis]
        if progress < MIN_PROGRESS_M or native.pose[axis] - lease.entry['xy'][axis] < MIN_PROGRESS_M:
            return 'insufficient_forward_progress_after_entry', None
        return None, dict(sample=sample, entry=lease.entry, forward_progress_m=progress,
                          progress_axis=axis, native_pose=native.pose, native_pose_g=native.stamp)

    def monitor(self):
        with self.node.lock:
            if self.closed:
                return
            now_ns = self.node.get_clock().now().nanoseconds
            if self.withdraw_until_ns is not None and now_ns >= self.withdraw_until_ns:
                planned = self.withdraw_until_ns
                self.withdraw_until_ns = None
                self.fault_event('withdrawal_ended', planned_end_g=planned / NS,
                                 normal_pose_available=super().fresh() is not None)
            # Let the actual monitor witness entry and validate the normal
            # sample first. A native cancellation always takes precedence.
            super().monitor()
            if self.closed or self.node.allocator.halted or self.fault_outcome != 'armed':
                return
            if now_ns < self.fault.trigger_ns:
                return
            if now_ns + self.fault.duration_ns > self.fault.deadline_ns:
                self.miss('eligible_trigger_window_elapsed')
                return
            lease = self.leases.get(self.fault.resource)
            reason, evidence = self.check_trigger(lease, now_ns / NS)
            if reason is not None:
                self.last_ineligible = reason
                return
            self.inject(lease, now_ns, evidence)

    def miss(self, reason):
        self.fault_outcome = 'missed'
        self.fault_event('missed', reason=reason, last_ineligible=self.last_ineligible)

    def inject(self, lease, now_ns, evidence):
        action, robot = lease.action, lease.robot
        self.fault_outcome = 'injected'
        self.identity = (robot, action.token, action.uuid)
        if self.fault.mode == 'pose_loss':
            self.withdraw_until_ns = now_ns + self.fault.duration_ns
        self.fault_event('injected', lease_id=lease.lease_id, token=action.token, uuid=action.uuid,
                         action_endpoint=f'/{robot}/{parent.ACTION}',
                         withdrawal_end_g=self.withdraw_until_ns / NS if self.withdraw_until_ns else None,
                         coordinate_cache_only=self.fault.mode == 'pose_loss', **evidence)
        if self.fault.mode == 'pose_loss':
            # Start the original stale tracker at the injection instant.
            super().monitor()
        else:
            native = self.node.allocator.robots[robot]
            native.cancel_requested = True
            native.condition = 'exp03_follow_path_fixture_cancel_requested'
            self.fault_event('cancel_requested', lease_id=lease.lease_id, token=action.token, uuid=action.uuid,
                             reason='explicit_fixture_cancel', original_owner_cancel_path=True)
            self.node.dispatch_requested_cancels()

    def observe(self, row):
        kind = row['kind']
        if kind == 'allocator_halted' and not self.closed:
            if self.fault_outcome == 'armed':
                self.miss('allocator_halted')
            if self.withdraw_until_ns is not None:
                self.fault_event('withdrawal_aborted', reason='allocator_halted',
                                 planned_end_g=self.withdraw_until_ns / NS)
                self.withdraw_until_ns = None
        result = super().observe(row)
        if self.identity is None or (row.get('robot'), row.get('token'),
                                     row.get('request_uuid', row.get('uuid'))) != self.identity:
            return result
        if kind == TRACK_CANCEL and self.fault.mode == 'pose_loss':
            self.fault_event('cancel_requested', lease_id=row['lease_id'], token=row['token'], uuid=row['request_uuid'],
                             reason=row['reason'], original_owner_cancel_path=True,
                             withdrawal_active=self.withdraw_until_ns is not None,
                             underlying_normal_pose_available=super().fresh() is not None,
                             ordinary_map_fresh=row.get('fresh_maps'))
        elif kind == 'a0_safety_ack' and row['original_kind'] == parent.RESULT:
            ack = row['safety_ack']
            self.terminal_ack = (ack.get('action') == parent.ACTION and ack.get('ok') is True
                                 and ack.get('event_observed') is True)
        elif kind == 'goal_terminal':
            action = self.actions[(row['robot'], row['token'])]
            lease = action.lease
            state = super().fresh()
            self.fault_event('native_terminal', lease_id=lease.lease_id, token=action.token, uuid=action.uuid,
                             raw_status=action.raw_status, terminal=action.terminal, a0_terminal_ack=self.terminal_ack,
                             lease_held=self.leases.get(lease.resource) is lease,
                             normal_sample=self.evidence(lease.resource, lease.robot, state) if state else None)
        return result


def main():
    repo = Path(__file__).resolve().parents[2]
    entry = Path(__file__).resolve().relative_to(repo).as_posix()
    ready = json.loads(Path(os.environ['EXP02_READY']).read_text())
    workorder = Path(os.environ['EXP02_WORKORDER']).resolve()
    if (ready['coordination_variant']['hq_bootstrap'] != entry or entry not in ready['exp02']['source_bindings']
            or workorder != (repo / ready['exp02']['workorder']).resolve()
            or os.environ.get('NET01_TIME_CONTROL') != '1' or os.environ.get('NET01_DIRECT_REFERENCE') != '1'
            or os.environ.get('ROS_DOMAIN_ID') != '92'
            or os.environ.get('NET01_SESSION_ID') != str(ready['network']['session_id'])
            or not all(ready.get(key) is True for key in ('execution_authorized', 'authorized_gz01_execution',
                                                        'authorized_net01_execution'))):
        raise ValueError('FollowPath fault requires its own sealed simulation-only A0 HQ entry')
    fault = load_profile(json.loads(workorder.read_text()))
    original = parent.FollowPathDispatch
    parent.FollowPathDispatch = lambda node, startup, goals, record, profile: FaultDispatch(
        node, startup, goals, record, profile, fault)
    try:
        return parent.main()
    finally:
        parent.FollowPathDispatch = original


if __name__ == '__main__':
    main()
