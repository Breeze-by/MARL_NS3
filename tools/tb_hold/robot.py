"""Waffle simulation hold study. Install in the task's isolated processes only.

Keep real source stamps, arrival times and the last valid samples. Age alone
does not revoke them during exploration. Command lifetimes are unchanged.
"""
from functools import partial
from math import isfinite
from types import SimpleNamespace

from tools.tb_t98.motion import START_NS, END_NS

STUDY = "waffle-last-received-v1"


def install_ports():
    """Install after tb_comm.limits so its original mask-age counters still run."""
    from tools.tb_t98.motion import MotionPermission

    halt = MotionPermission.halt
    receive = MotionPermission.mask_received

    def hold_mask(gate,fault=None):
        if fault=='robot_mask_timeout' and gate.mask is not None and START_NS<=gate.now<END_NS:
            if gate.report.get('last_stale_mask_ns')!=gate.mask:
                gate.report['last_stale_mask_ns'] = gate.mask
                gate.record('stale_motion_mask',mask_ns=gate.mask,age_ns=gate.now-gate.mask)
            return
        halt(gate,fault)

    def mask_received(gate,stamp):
        previous = gate.mask
        receive(gate,stamp)
        if (not gate.halted and previous is not None and gate.mask>previous
                and gate.report.get('last_stale_mask_ns')==previous):
            gate.record('held_mask_replaced',previous_ns=previous,mask_ns=gate.mask,
                        age_ns=gate.now-gate.mask)

    MotionPermission.halt = hold_mask
    MotionPermission.mask_received = mask_received


def note_command(gate,command):
    """Record actual nonzero outputs under the same lock as the permission check."""
    if (gate.mask==gate.report.get('last_stale_mask_ns')
            and (command.linear.x or command.angular.z)):
        gate.record('command_with_stale_mask',mask_ns=gate.mask,age_ns=gate.now-gate.mask,
                    linear_x=command.linear.x,angular_z=command.angular.z)


def usable(peer,state,now):
    if not START_NS/1e9<=now<END_NS/1e9:
        return peer.state_fresh(state,now)
    if not state or not state['ready']:
        return False
    generated = state['generated_sim']
    return (isfinite(generated) and now-generated>=-peer.CLOCK_QUANTUM-1e-6 and all(
        isfinite(state['odom_stamps'][r]) and isfinite(state['correction_stamps'][r])
        and generated-state['odom_stamps'][r]>=-peer.CLOCK_QUANTUM-1e-6
        and generated-state['correction_stamps'][r]>=-peer.CORRECTION_FUTURE-1e-6
        for r in peer.ROBOTS))


def install_gateway():
    """Only change the gateway's use of remote samples, never local Nav2 readiness."""
    import delivery_guard as delivery
    from action_wire import ActionWire

    peer = delivery.frozen
    original_reason = delivery.DeliveryGuard.reason
    poll = ActionWire.poll_readiness

    def reason(guard,*,receipt_sim_ns=None):
        if not guard.integer_sim_receipt or not guard.armed:
            return original_reason(guard,receipt_sim_ns=receipt_sim_ns)
        stamp = guard.sim_now_ns() if receipt_sim_ns is None else receipt_sim_ns
        result = original_reason(guard,receipt_sim_ns=stamp)
        if not START_NS<=stamp<END_NS or result not in (None,'health_heartbeat_stale','bound_mask_receipt_stale'):
            return result
        # A receipt timeout short-circuits the original source checks. Check
        # both samples even when one receipt has already exceeded the limit.
        now = stamp/1e9
        for field,state in (('health',guard.health),('mask',guard.mask['bound_state'])):
            if not usable(peer,state,now):
                return field+'_invalid_source'
            receipt = getattr(guard,field+'_receipt_sim_ns')
            if (stamp-receipt>getattr(guard,field+'_receipt_limit_ns') or not peer.state_fresh(state,now)):
                seen = '_stale_'+field
                if getattr(guard,seen,None)!=state['sequence']:
                    setattr(guard,seen,state['sequence'])
                    guard.events.append(dict(kind='stale_'+field,sim_ns=stamp,receipt_ns=receipt,
                        sequence=state['sequence'],generated_sim=state['generated_sim'],
                        odom_stamps=state['odom_stamps'],correction_stamps=state['correction_stamps']))
        return None

    def poll_readiness(action):
        if action.robot is not None or action.business_clock_basis!='ros-sim-v1':
            return poll(action)
        now = action.now()
        if not START_NS<=now<END_NS:
            return poll(action)
        for robot in action.robots:
            if not action.ready[robot]:
                continue
            receipt = action.ready_received[robot]
            gap = now-receipt
            if gap>500_000_000:
                action._transport_event('previous_readiness_limit',robot=robot,gap_ns=gap)
            if gap>action.timeout:
                action._transport_event('stale_readiness',robot=robot,gap_ns=gap,
                                        receipt_ns=receipt,rpc_id=action.ready_sequence[robot])

    # Narrow this binding to DeliveryGuard. Keep peer.state_fresh itself and
    # its source-age globals intact for the other consumers and diagnostics.
    delivery.frozen = SimpleNamespace(state_fresh=partial(usable,peer))
    delivery.DeliveryGuard.reason = reason
    ActionWire.poll_readiness = poll_readiness
