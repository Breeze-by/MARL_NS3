"""Waffle gateway overlay: MR3 enqueue, ns-3 receive, ordered ROS dispatch."""
from functools import partial
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

if __name__=='__main__':
    sys.path.insert(1,str(Path(__file__).resolve().parents[2]))

from tools.tb_comm import limits
from tools.tb_t98 import gateway
from tools.tb_wifi.radio import BACKEND, Radio, online_profile


def install(mode):
    from tools.tb_t98 import runtime

    init = runtime.Monitor.__init__
    def initialize(self,ready):
        if ready['tb_wifi']!=online_profile(mode,ready['fixed_seeds']['physics_seed'],ready['network']['session_id']):
            raise ValueError('Wi-Fi treatment differs from the admitted order')
        init(self,ready)
        self.transport_args[:0] = ['--wifi',mode]
    runtime.WRAPPER = str(Path(__file__).resolve())
    runtime.Monitor.__init__ = initialize


def connect(queue):
    """A global one-frame-at-a-time transport would serialize all radio users.
    Submit a whole clock interval together. Reorder only after TCP receipt.
    """
    from rclpy.clock import JumpThreshold
    from rclpy.duration import Duration

    admit,radio = queue.admit,queue.tcp
    # Observe the very same R92 clock used by send(), not the clock relay.
    # The gateway services this node and business callbacks on one thread.
    clock = queue.owner.r.get_clock()
    radio.anchor(clock.now().nanoseconds,time.monotonic_ns())

    def advance(change):
        observed = time.monotonic_ns()
        # Do not re-enter clock.now() from a clock update callback.
        radio.anchor(radio.latest+change.delta.nanoseconds,observed)

    threshold = JumpThreshold(min_forward=Duration(nanoseconds=1),
                              min_backward=Duration(nanoseconds=-1),on_clock_change=False)
    radio.clock_handle = clock.create_jump_callback(threshold,post_callback=advance)

    def submit(frame,now,sim):
        admit(frame,now,sim)
        packet,row = queue.pending.pop()
        radio.submit(packet,row)
        # Retain only the original timing record in the release queue.
        queue.pending.append((packet[5],row))  # MR3 channel, including supervision 0

    def release(now,sim,phase):
        try:
            # When only deferred, already received frames remain, starting
            # an empty worker step could leave an unanswered RPC at close.
            if radio.waiting or len(radio.arrivals)<len(queue.pending):
                radio.pump(sim,phase=='closing_drain')
        except (OSError,ValueError) as exc:
            queue.owner.fail(f'MR3 Wi-Fi transport: {exc}')
            return []
        return release_channels(queue.pending,radio.arrivals,sim,phase)
    queue.admit,queue.release_due = submit,release


def release_channels(pending,arrivals,sim,phase,*,defer=None):
    """A missing receipt blocks only that connection, in both directions."""
    frames = []
    if not arrivals:
        return frames
    blocked = set()
    for _ in range(len(pending)):
        channel,row = pending.popleft()
        if channel in blocked or row['sequence'] not in arrivals:
            blocked.add(channel)
            pending.append((channel,row))
            continue
        # An optional application wait starts only after ordered TCP receipt.
        # It must not stall unrelated traffic on this connection.
        if defer and defer(row,sim,phase):
            pending.append((channel,row))
            continue
        stamp = time.monotonic_ns()
        row.update(release_monotonic_ns=stamp,release_sim_ns=sim,release_phase=phase,
                   injected_hold_ns=0,release_overshoot_ns=stamp-row['due_monotonic_ns'])
        frames.append(arrivals.pop(row['sequence']))
    return frames


def factory(config):
    # Keep the original Action forwarding and graph checks. Accept only
    # frames tagged by our completed ns-3 receiver for this session.
    create = limits.with_limits(gateway.d0_gateway,[
        ("'ROS_LOCAL_WALL_DELAY_FIFO'",repr(BACKEND)),
        ('D0 accepts only','Wi-Fi accepts only')])

    def build(*args):
        class WifiGateway(create(*args)):
            def __init__(self,*args,**kwargs):
                super().__init__(*args,**kwargs)
                connect(self.delay_queue)
                self.record('tb_wifi_profile',profile=config,worker_pid=self.delay_queue.tcp.child.pid)

            def record(self,kind,**fields):
                if kind=='ros_delay_proxy_entry':
                    fields['business_backend'] = BACKEND
                super().record(kind,**fields)

            def _close(self):
                closed = super()._close()
                if not self.delay_queue.tcp.clean:
                    self.failure = self.failure or 'Wi-Fi worker exit or pending frames'
                    self.record('tb_wifi_failed_close',reason=self.failure)
                    return False
                return closed

            def models(self,message):
                super().models(message)
                radio = self.delay_queue.tcp
                for i in (1,2,3):
                    name = f'tb{i}'
                    if name in message.name:
                        pose = message.pose[message.name.index(name)].position
                        radio.positions[i-1] = (pose.x,pose.y,.15)
                        radio.model_updates += 1
        return WifiGateway
    return build


def main():
    if sys.argv[2]!='--wifi' or sys.argv[4]!='--transport':
        raise ValueError('Expected Wi-Fi gateway with a sealed profile')
    mode = sys.argv[3]
    del sys.argv[2:4]
    ready = json.loads(Path(os.environ['EXP02_READY']).read_bytes())
    directory = Path(os.environ['BASE01_RUN_DIR'])
    config = online_profile(mode,ready['fixed_seeds']['physics_seed'],ready['network']['session_id'])
    if config!=ready['tb_wifi'] or directory!=Path('/mnt')/ready['case_relative_phase']:
        raise ValueError('Mismatched gateway session, case or Wi-Fi profile')
    limits.install_gateway()
    link = partial(Radio,directory=directory,config=config,starts=ready['common_start_xy_yaw'])
    with patch.multiple(gateway,Loopback=link,d0_gateway=factory(config)):
        return gateway.main()


if __name__=='__main__':
    raise SystemExit(main())
