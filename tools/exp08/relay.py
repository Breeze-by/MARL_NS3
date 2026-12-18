"""EXP-08 robot-side velocity permission, using EXP-03's real driver watchdog.

The original A0 stop writers and DDS source receipt, odometry/TF windows,
controller identity and zero-consumption checks are unchanged. Replace only
the single static doorway permission with a dynamic resource snapshot.
"""
from dataclasses import dataclass
import math
import re
import time
from unittest.mock import patch

from tools.exp03 import exploration_relay as base
from tools.exp03.exploration_fence import PlatformBound, _bounded
from tools.exp03.resource_leasing import ROBOTS, bounds
from .explore_config import (BODY, ENVELOPE, MAX_PLAN_AGE, MAX_SAMPLE_AGE, PERMIT_TOPIC,
                             STOP_TRAVEL, VERSION, PARK_CLEARANCE, case_config, private_topic)
from .geometry import SIDES, beyond, gap, path_distance, touches


BOUND = PlatformBound('EXP08 Waffle simulation screen from C11r and Rooms H1.1',
                      BODY, STOP_TRAVEL, .26, 1., MAX_SAMPLE_AGE)


@dataclass(frozen=True)
class Lease:
    lease_id: str
    owner: str
    token: int
    bounds: tuple
    exit_side: str


@dataclass(frozen=True)
class Permit:
    seq: int
    issued_g: float
    expires_g: float
    active_uuid: str | None
    request_g: float | None
    target: tuple | None
    lease: Lease | None
    owner: str | None
    nav_uuid: str | None
    waiting_xy: tuple
    follow: None = None


def decode(row, robot):
    seq, g, expiry = row['seq'], row['issued_g'], row['expires_g']
    if (row['version'] != VERSION or row['robot'] != robot or type(seq) is not int or seq < 0
            or not all(map(base.number, (g, expiry))) or not 0 <= g < expiry <= g+base.PERMIT_SIM_S):
        raise ValueError('Invalid permit lifetime or identity')
    data = row['lease']
    lease = None
    if data is not None:
        lease = Lease(data['lease_id'], data['robot'], data['token'],
                      bounds(data['bounds']), data['exit_side'])
        if (not lease.lease_id or lease.owner not in ROBOTS or type(lease.token) is not int
                or lease.token < 1 or lease.exit_side not in SIDES):
            raise ValueError('Invalid lease identity')
    action = row['action']
    uuid = target = request_g = None
    owner = robot if lease and lease.owner == robot else None
    if action is not None:
        uuid, target, request_g = action['uuid'], tuple(action['target']), action['request_g']
        if (not isinstance(uuid, str) or not re.fullmatch('[0-9a-f]{32}', uuid) or uuid == '0'*32
                or len(target) != 2 or not all(map(base.number,target)) or not 0 < request_g <= g
                or (owner and action['token'] != lease.token)):
            raise ValueError('Unbound navigation epoch')
    waiting = tuple(tuple(p) for p in row['waiting_xy'])
    if any(len(p)!=2 or not all(map(base.number,p)) for p in waiting):
        raise ValueError('Invalid waiting vehicle position')
    return Permit(seq, g, expiry, uuid, request_g, target, lease, owner, uuid if owner else None, waiting)


class ActionSource(base.ActionSource):
    def admits(self, source, at, wall_ns, limit, permit):
        return bool(permit and permit.active_uuid and self.navigate == {permit.active_uuid: base.EXECUTING}
                    and super().admits(source, at, wall_ns, limit, permit))


class DriveState(base.DriveState):
    plan = None

    def received_permit(self, row, robot, at, *, nav_lease):
        permit = decode(row, robot)
        if permit.seq <= self.seq:
            return
        previous = self.permit[0] if self.permit else None
        if (previous is None or previous.nav_uuid != permit.nav_uuid or previous.lease != permit.lease
                or permit.issued_g >= previous.expires_g or at-self.permit[1] > base.PERMIT_WALL_S*base.NS):
            self.nav_since = at if permit.nav_uuid else None
        self.seq, self.permit = permit.seq, (permit, at)


def allows_command(*, robot, now_g, pose, measured, command, bound, current_owner=None,
                   current_lease=None, current_nav_uuid=None, **_):
    if (pose.robot != robot or pose.frame != 'merge_map' or command.source not in ('smoother','behavior')
            or not base.fresh(pose.stamp_g, now_g, bound.max_sample_age_s)
            or not _bounded(measured, now_g, bound) or not _bounded(command.velocity, now_g, bound)):
        return False
    if current_lease is None:
        return current_owner is None and command.nav_uuid is None
    if current_lease.owner == robot:
        return bool(current_owner == robot and current_nav_uuid and command.nav_uuid == current_nav_uuid)
    return current_owner is None and gap(current_lease.bounds, (pose.x, pose.y)) > STOP_TRAVEL


def plan_reason(permit, plan, now_g, xy):
    """Verify the local path independently, including Nav2 replacement plans."""
    if permit.lease is None:
        return None
    if not plan or plan[0] < permit.request_g or not base.fresh(plan[0], now_g, MAX_PLAN_AGE):
        return 'plan_stale'
    stamp, route = plan
    if math.dist(route[-1], permit.target) > .5:
        return 'plan_endpoint'
    if permit.owner is not None:
        if not beyond(permit.lease.bounds, route[-1], permit.lease.exit_side):
            return 'plan_exit_obstructed'
        if any(path_distance(other,route) < PARK_CLEARANCE for other in permit.waiting_xy):
            return 'replacement_into_waiting_position'
        if path_distance(xy, route) > ENVELOPE:
            return 'plan_deviation'
    elif touches(permit.lease.bounds, route):
        return 'replacement_into_unleased_area'
    return None


def executor_factory():
    """Add local plan receipts to the same single-threaded relay executor."""
    from nav_msgs.msg import Path
    from rclpy.time import Time
    from tf2_ros import TransformException

    executor = _original_executor()
    add_node = executor.add_node

    def attach(node):
        original_permission = node.permitted
        original_decision = node.decision

        def on_plan(robot, msg, info):
            state = node.states[robot]
            stamp = base.stamp(msg.header.stamp)
            if state.plan is not None and stamp < state.plan[0]:
                return
            state.plan = None
            if msg.poses and msg.header.frame_id == 'map' and node.source(info, base.CORRECTION_WALL_S):
                try:
                    t = node.tf[robot].lookup_transform('merge_map', 'map',
                                                       Time.from_msg(msg.header.stamp)).transform
                except TransformException:
                    node.recheck(robot)
                    return
                q = t.rotation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                c, s = math.cos(yaw), math.sin(yaw)
                points = [(t.translation.x+c*p.x-s*p.y, t.translation.y+s*p.x+c*p.y)
                          for p in (item.pose.position for item in msg.poses)]
                if all(math.isfinite(v) for p in points for v in p):
                    state.plan = stamp, points
            node.recheck(robot)

        for robot in ROBOTS:
            node.create_subscription(Path, f'/{robot}/plan', node.for_robot(on_plan, robot), 1)

        def permitted(robot, source, velocity, at):
            reason = original_permission(robot, source, velocity, at)
            if reason is not None:
                return reason
            permit = node.states[robot].permit[0]
            if permit.lease is None:
                return None
            inputs, reason = node.live_samples(robot, time.time_ns())
            if reason is not None:
                return reason
            pose = inputs[0][0]
            return plan_reason(permit, node.states[robot].plan, node.now_g, (pose.x,pose.y))

        def decision(robot, reason):
            state = node.states[robot]
            allowed = reason.startswith('forward_')
            lease = state.permit[0].lease if state.permit else None
            uuid = next(iter(state.action.navigate), None)
            key = (reason, uuid, lease.lease_id if lease else None)
            if key != getattr(state, 'motion_key', None):
                state.motion_key = key
                node.record('motion', robot=robot, uuid=uuid, allowed=allowed,
                            lease_id=key[-1], reason=reason)
            original_decision(robot, reason)

        node.permitted = permitted
        node.decision = decision
        return add_node(node)

    executor.add_node = attach
    return executor


_original_executor = base.metadata_executor


def load_case(env):
    case, session, _ = case_config(env)
    return case, session, BOUND, None, {}, None, True, None


def main():
    # These bindings are private to the one opt-in relay process. No edits
    # to the earlier coordinator, fixed resource, guard or shutdown code.
    with patch.multiple(base, load_case=load_case, NODE='exp08_relay', VERSION=VERSION,
                        EVENTS='exp08-relay.jsonl', PERMIT_TOPIC=PERMIT_TOPIC,
                        private_topic=private_topic, DriveState=DriveState,
                        ActionSource=ActionSource, allows_command=allows_command,
                        metadata_executor=executor_factory):
        base.main()


if __name__ == '__main__':
    main()
