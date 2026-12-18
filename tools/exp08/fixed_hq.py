"""EXP-08 fixed gates using the same ownership and release policy as exploration."""
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.exp03 import resource_bootstrap as base, recovery_bootstrap as recovery
from tools.exp03 import recovery_fault_bootstrap as fault
from tools.exp08 import execution
from tools.exp08.fixed_orders import with_clearance


def past_exit(bounds, target, xy):
    """Each original fixed visit has a single designated exit side."""
    for axis in (0, 1):
        if target[axis] > bounds[axis+2]:
            return xy[axis] > bounds[axis+2] + base.RADIUS_M
        if target[axis] < bounds[axis]:
            return xy[axis] < bounds[axis] - base.RADIUS_M
    raise ValueError('The final endpoint of a passage must be outside the resource')


class CheckedDispatch(base.ResourceDispatch):
    """Retain the enrolled order, Nav2 path checks and original UUID registry."""
    def __init__(self, *args, **kwargs):
        self.acks = {}
        super().__init__(*args, **kwargs)

    def observe(self, row):
        super().observe(row)
        if row['kind'] != 'a0_safety_ack' or row['not_dispatched']:
            return
        robot, token, uid = row['robot'], row['token'], row['request_uuid']
        ack = row['safety_ack']
        role = ack['kind']
        if ((ack['session_id'],ack['robot'],ack['token'],ack['uuid'])
                == (self.session,int(robot[2:]),token,uid) and ack['ok'] is True
                and row['original_kind'] == 'rl_actual_nav2_goal_'+role
                and ack.get('registered' if role=='request' else 'event_observed') is True):
            self.acks.setdefault((robot,token),{})[role] = uid

    def closed_action(self, action):
        robot = action.goal.robot
        native = self.node.allocator.robots[robot]
        acks = self.acks.get((robot,action.token),{})
        return execution.action_closed(
            uuid=action.uuid, raw_status=action.raw_status, terminal=action.terminal,
            accepted=acks.get('response') if action.accepted_g is not None
                     and acks.get('request') == action.uuid else None,
            result_ack=acks.get('result'), handle_free=robot not in self.node.goal_handles,
            idle=native.state == 'idle' and native.token == action.token)

    def stationary(self, robot):
        r = self.node.allocator.robots[robot]
        return (0 <= self.node.now()-r.stamp <= base.MAX_POSE_AGE_S
                and math.hypot(*r.velocity[:2]) < .01 and abs(r.velocity[2]) < .03)

    def eligibility(self, goal, state, planned_g):
        if not super().eligibility(goal,state,planned_g):
            return False
        enrolled = self.profile.by_goal.get(goal.goal_id)
        if enrolled is None:
            return True
        rid, _, leg = enrolled
        lease = self.leases.get(rid)
        sample = self.evidence(rid,goal.robot,state)
        if not execution.may_grant(owner=goal.robot,occupants=sample['occupied_by'],
                                    held_by=lease.robot if lease else None,continuation=leg>0):
            self.waiting_for(goal,planned_g,'ownership_gate',rid,lease,sample=sample)
            return False
        if lease and not self.closed_action(lease.action):
            self.waiting_for(goal,planned_g,'prior_registry_not_closed',rid,lease)
            return False
        return True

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
                action, rid, robot = lease.action, lease.resource, lease.robot
                sample = self.evidence(rid,robot,state)
                intruders = set(sample['occupied_by']) - {robot}
                if intruders:
                    self.lease_event('violation',lease,reason='nonowner_estimated_footprint_in_resource',
                                     robots=sorted(intruders),sample=sample)
                    self.node.halt('exp08_resource_nonowner_occupancy')
                    return
                if (lease.entry is None and action.accepted_g is not None
                        and sample['odom_g'] >= action.accepted_g and sample['footprint_gap_m'] <= 0):
                    lease.entry = sample
                    self.lease_event('entry',lease,sample=sample,
                                     basis='occupied_at_grant' if lease.occupied_at_grant
                                     else 'first_observed_occupied_after_clear_grant')
                closed = (lease.leg == len(lease.chain)-1 and self.closed_action(action)
                          and self.stationary(robot))
                release = execution.advance_clear(lease.clear, sample,
                    entered_g=lease.entry['odom_g'] if lease.entry else None,
                    terminal_g=action.terminal_g if closed else None,
                    direction_ok=past_exit(self.profile.resources[rid].bounds,
                                           self.goals[lease.chain[-1]].target,sample['xy']))
                if lease.clear and lease.clear[-1] is sample:
                    self.lease_event('clear',lease,sample=sample,clear_count=len(lease.clear))
                if release:
                    self.lease_event('release',lease,reason='terminal_and_consecutive_clear_after_entry',
                                     terminal=action.terminal,terminal_g=action.terminal_g,
                                     entry=lease.entry,clear_samples=lease.clear)
                    del self.leases[rid]
                    self.next_chain[rid] += 1


class ClearanceDispatch(recovery.RecoveryDispatch, CheckedDispatch):
    """The one extra move is part of the existing lease, never a new visit."""
    def check_recovery(self, lease):
        if (not lease or lease.chain_index != self.recovery.chain_index
                or lease.action.goal.goal_id != self.recovery.parent_goal_id or not lease.entry):
            return 'no_enrolled_parent_entry', None
        original, robot = lease.action, lease.robot
        native = self.node.allocator.robots[robot]
        state = self.fresh()
        sample = self.evidence(lease.resource,robot,state) if state else None
        if not execution.may_clear_once(closed=self.closed_action(original),
                idle=native.state == 'idle',handle_free=robot not in self.node.goal_handles,
                stationary=self.stationary(robot),owner=robot,
                occupants=sample['occupied_by'] if sample else (),
                attempted=self.recovery_state != 'armed',
                fresh=bool(sample and original.terminal_g is not None
                           and sample['odom_g'] > original.terminal_g
                           and sample['peer_sequence'] > lease.entry['peer_sequence'])):
            return 'unverified_terminal_stop_or_occupancy', sample
        if self.recovery.resource == 'intersection' and original.raw_status not in (5,6):
            return 'no_failure_for_S07_recovery', sample
        zone = self.regions[self.recovery_goal.goal_id]
        if base.region.contains(zone.bounds,original.target):
            return 'original_selected_endpoint_in_recovery_zone', sample
        goal, _ = base.region.resolve_endpoint(self.node,self.recovery_goal,zone)
        x,y = sample['xy']
        steps = max(1,math.ceil(math.dist((x,y),goal.target)/.05))
        # A short same-owner straight exit in known, admissible cells. Nav2 and
        # its original peer/obstacle checks still plan and execute the motion.
        for i in range(1,steps+1):
            if not self.node.allocator.local_goal_valid(
                    robot,x+(goal.target[0]-x)*i/steps,y+(goal.target[1]-y)*i/steps):
                return 'unverified_exit_cells', sample
        sample.update(clearance_target=goal.target, owner_velocity=native.velocity,
                      owner_pose_g=native.stamp, exit_probes=steps)
        return None, sample


class DelayDispatch(fault.RecoveryFaultDispatch, ClearanceDispatch):
    """Apply S07's existing exact-handle cancellation through the shared gates."""


def main():
    order = with_clearance(json.loads(Path(os.environ['EXP02_WORKORDER']).read_text()))
    session = int(os.environ['NET01_SESSION_ID'])

    def dispatch(node,startup,goals,record):
        if 'resource_recovery' in order:
            extra = order['exp08_clearance']['goal']
            supplementary = base.fixed.FixedGoal(extra['goal_id'],extra['robot'],(extra['x'],extra['y']),
                                                round(extra['release_g']*base.fixed.NS))
            delayed = 'resource_recovery_fault' in order
            profile = (fault if delayed else recovery).load_profile(order)
            cls = DelayDispatch if delayed else ClearanceDispatch
            instance = cls(node,startup,(*goals,supplementary),record,profile,session)
        else:
            instance = CheckedDispatch(node,startup,goals,record,base.region.load_regions(order),
                                       base.load_profile(order))
            instance.session = session
        record('exp08_fixed_executor', session=session, dispatch=type(instance).__name__,
               solver=order['exp03_discrete_plan']['algorithm'],
               visits=order['exp03_discrete_plan']['resource_visits'])
        return instance

    with patch.object(base.fixed,'FixedDispatch',dispatch):
        return base.fixed.main()


if __name__ == '__main__':
    raise SystemExit(main())
