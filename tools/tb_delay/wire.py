"""One-way wall hold before MR3 TCP. The v2.3.0 D0 adapter stays at zero."""
from collections import Counter, defaultdict
from functools import partial
import json
from pathlib import Path
import sys
from time import monotonic_ns
from unittest.mock import patch

if __name__ == '__main__':
    sys.path.insert(1, str(Path(__file__).resolve().parents[2]))

from tools.tb_t98 import gateway
from tools.tb_t98.protocol import Loopback, check_route
from tools.tb_t98.transport import TRANSPORT


DELAYS = (0, 100, 200, 300, 400, 500)
SUPERVISION = (89, 95)
NS_PER_MS = 1_000_000


def delay_ns(ms):
    if type(ms) is not int or ms not in DELAYS:
        raise ValueError('Expected an integer MR3 delay in 0, 100, 200, 300, 400, 500 ms')
    return ms * NS_PER_MS


class DelayedLoopback(Loopback):
    def __init__(self, session, *, ms):
        self.delay_ns = delay_ns(ms)
        super().__init__(session)

    def transfer(self, packet, evidence):
        # SocketFIFO retains this head on None and services the original ROS,
        # time-control and guard lanes. Never restart a hold after short I/O.
        due = evidence['capture_monotonic_ns'] + self.delay_ns
        if 'mr3_first_attempt_ns' not in evidence:
            evidence.update(mr3_delay_ns=self.delay_ns, mr3_due_monotonic_ns=due,
                            mr3_first_attempt_ns=None)
        now = monotonic_ns()
        if now < due:
            return None
        if evidence['mr3_first_attempt_ns'] is None:
            evidence['mr3_first_attempt_ns'] = now
        return super().transfer(packet,evidence)


def install(ms):
    """Call once in the order-owned runner, before constructing Monitor."""
    from tools.tb_t98 import runtime

    nominal = delay_ns(ms)
    initialize = runtime.Monitor.__init__

    def delayed(self, ready):
        setting = ready['mr3_delay']
        if (setting['base'] != 'D0' or delay_ns(setting['one_way_wall_ms']) != nominal
                or setting['supervision_flows'] != list(SUPERVISION)
                or ready['tb_t98'].get('transport') != TRANSPORT):
            raise ValueError('MR3 delay differs from the sealed order')
        initialize(self,ready)
        self.transport_args[:0] = ['--mr3-delay-ms',str(ms)]

    runtime.WRAPPER = str(Path(__file__).resolve())
    runtime.Monitor.__init__ = delayed


def main():
    # Preserve the mirror fd and every argument of the original gateway.
    if sys.argv[2:3] != ['--mr3-delay-ms'] or sys.argv[4:6] != ['--transport',TRANSPORT]:
        raise ValueError('Expected the isolated MR3 gateway with an explicit delay')
    ms = int(sys.argv[3])
    delay_ns(ms)
    del sys.argv[2:4]
    with patch.object(gateway,'Loopback',partial(DelayedLoopback,ms=ms)):
        return gateway.main()


def distribution(ns):
    if not ns:
        return None
    data = sorted(ns)
    n = len(data)
    return dict(min=data[0]/NS_PER_MS,mean=sum(data)/(n*NS_PER_MS),
                p50=data[(50*n-1)//100]/NS_PER_MS,p95=data[(95*n-1)//100]/NS_PER_MS,
                max=data[-1]/NS_PER_MS)


def verify(case, ms):
    """Check the entire admission epoch against the completed original audit."""
    nominal = delay_ns(ms)
    case = Path(case)
    audit = json.loads((case.parent/'audit'/f'{case.name}.json').read_text())
    with (case/'ros-delay-queue.json').open() as stream:
        queue = json.load(stream)
    if (audit['case'] != case.name or audit['gateway']['transport'] != TRANSPORT
            or queue['schema'] != 'ros-local-wall-delay-fifo-v1' or queue['delay_ns'] != 0
            or queue['clock'] != 'time.monotonic_ns' or queue['close']['admitted_frames_pending'] != 0
            or not queue['frames']):
        raise ValueError('Expected a closed D0 base FIFO and its audited deliveries')
    topics = {1:'maps',2:'odom',10:'masks',13:'shared_maps',14:'plans'}
    actions = {0:'goals',1:'goal_responses',2:'result_requests',3:'results',
               4:'cancel_requests',5:'cancel_responses',6:'feedback',7:'status'}
    groups = defaultdict(list)
    counts = Counter()
    previous_capture = previous_release = 0
    for n, frame in enumerate(queue['frames'],1):
        flow = frame['flow']
        check_route(frame['sender'],frame['receiver'],flow,frame['rpc_id'],audit['session'])
        captured, released = frame['capture_monotonic_ns'], frame['release_monotonic_ns']
        due = captured+nominal
        sim = frame['release_sim_ns']-frame['capture_sim_ns']
        if (frame['sequence'] != n or frame['due_monotonic_ns'] != captured
                or frame.get('mr3_delay_ns') != nominal or frame.get('mr3_due_monotonic_ns') != due
                or type(frame.get('mr3_first_attempt_ns')) is not int
                or not previous_capture <= captured <= due <= frame['mr3_first_attempt_ns']
                <= frame['tcp_sent_monotonic_ns'] <= frame['tcp_received_monotonic_ns'] <= released
                or previous_release > frame['mr3_first_attempt_ns'] or sim < 0
                or frame['injected_hold_ns'] != released-captured):
            raise ValueError(f'Invalid MR3 timing for frame {n}, flow {flow}')
        previous_capture, previous_release = captured, released
        counts[str(flow)] += 1
        sample = (released-captured,sim)
        groups['all'].append(sample)
        if flow in SUPERVISION:
            groups['supervision'].append(sample)
        else:
            groups['uplink' if frame['sender'] else 'downlink'].append(sample)
            key = (actions if flow>=200 else topics).get(flow%20)
            if key:
                groups[key].append(sample)
    if counts != Counter(audit['gateway']['frames_by_flow']):
        raise ValueError('MR3 timing population differs from the original delivery audit')
    summary = {}
    for key in ('all','uplink','downlink','supervision',*topics.values(),*actions.values()):
        rows = groups[key]
        summary[key] = dict(n=len(rows),wall_ms=distribution([r[0] for r in rows]),
                            sim_ms=distribution([r[1] for r in rows]))
    return dict(nominal_ms=ms,frames=len(queue['frames']),groups=summary,
                scope='All FIFO admissions including 89/95 and shutdown. Capture to release, '
                      'host monotonic and observed R92 clock, nearest-rank percentiles. '
                      'Excludes downstream ROS scheduling and algorithm use.')


if __name__ == '__main__':
    raise SystemExit(main())
