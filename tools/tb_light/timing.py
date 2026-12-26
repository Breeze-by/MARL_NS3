"""Passive instrumentation for the isolated compact/light orders.

The gateway runs the send and receive callbacks on one thread. Measure the
existing codec calls inside the complete CompactRadio methods, including
their existing hashes and queue bookkeeping in the outer measurements.
"""
from collections import Counter
from time import monotonic_ns,thread_time_ns
from unittest.mock import patch

from tools.tb_compact import codec
from tools.tb_t98.protocol import HEADER
from tools.tb_t98.motion import START_NS,CLOCK_QUANTUM_NS


def _measure(row,key,fn,*args):
    start = monotonic_ns()
    cpu = thread_time_ns()
    value = fn(*args)
    cost = thread_time_ns()-cpu
    stop = monotonic_ns()
    row[key+'_start_ns'] = start
    row[key+'_end_ns'] = stop
    row[key+'_cpu_ns'] = cost
    return value


def timed_radio(base):
    class TimedRadio(base):
        def submit(self,packet,row):
            if row['flow'] not in codec.FLOWS:
                return super().submit(packet,row)
            row['pending_submit'] = len(self.queue)
            encode = codec.encode
            with patch.object(codec,'encode',lambda data:_measure(row,'encode',encode,data)):
                return _measure(row,'submit',super().submit,packet,row)

        def complete(self,packet,rx_ns):
            flow,seq = HEADER.unpack_from(packet)[6:8]
            if flow not in codec.FLOWS:
                return super().complete(packet,rx_ns)
            row = self.in_flight[seq]
            row.update(complete_sim_ns=self.latest,pending_release=len(self.arrivals),
                       outstanding_wifi=len(self.in_flight))
            decode = codec.decode
            with patch.object(codec,'decode',lambda data:_measure(row,'decode',decode,data)):
                return _measure(row,'complete',super().complete,packet,rx_ns)
    return TimedRadio


def install_ports():
    """Observe the actual car-domain takes and permission check on each clock advance."""
    from tools.tb_t98.motion import MotionPermission
    receive,clock = MotionPermission.mask_received,MotionPermission.clock

    def measured_take(gate,stamp):
        before = monotonic_ns()
        receive(gate,stamp)
        gate.report.setdefault('mask_receipts',[]).append((stamp,gate.now,before))

    def measured_clock(gate,stamp):
        previous = gate.now
        clock(gate,stamp)
        if stamp!=previous and not gate.halted and stamp>=START_NS:
            gate.report.setdefault('mask_age_ticks',[]).append((stamp,gate.mask))

    MotionPermission.mask_received = measured_take
    MotionPermission.clock = measured_clock


def install_observer(observer):
    """Record the same local wall-clock heartbeat the observer checks for staleness."""
    receive = observer.network_status

    def measured_status(node,message):
        receive(node,message)
        node.event('timing_gateway_received',sent_ns=node.network_state['gateway_monotonic_ns'],
                   received_ns=round(node.network_received*1e9))

    observer.network_status = measured_status


def step_load(frames,end_ns):
    """Attribute processing to the actual R92 callback clock, including idle 10 ms steps."""
    ticks = [Counter() for _ in range(START_NS,end_ns,CLOCK_QUANTUM_NS)]
    for f in frames:
        if f['flow'] not in codec.FLOWS:
            continue
        for outer,inner,stamp in (('submit','encode','capture_sim_ns'),('complete','decode','complete_sim_ns')):
            t = f[stamp]
            if START_NS<=t<end_ns:
                step = ticks[(t-START_NS)//CLOCK_QUANTUM_NS]
                step[inner] += 1
                for stage,key in (('path',outer),('codec',inner)):
                    step[stage+'_wall_ns'] += f[key+'_end_ns']-f[key+'_start_ns']
                    step[stage+'_cpu_ns'] += f[key+'_cpu_ns']
    return ticks


def verify(frames,end_ns):
    counted = 0
    for f in frames:
        if f['flow'] not in codec.FLOWS:
            continue
        measured = ('submit','encode','decode','complete')
        times = [f[k] for k in (
            'capture_monotonic_ns','submit_start_ns','encode_start_ns','encode_end_ns','submit_end_ns',
            'wifi_submit_monotonic_ns','complete_start_ns','wifi_return_monotonic_ns',
            'decode_start_ns','decode_end_ns','complete_end_ns','release_monotonic_ns')]
        if (times!=sorted(times) or any(f[k+'_cpu_ns']<0 for k in measured)
                or f['encode_cpu_ns']>f['submit_cpu_ns'] or f['decode_cpu_ns']>f['complete_cpu_ns']
                or not f['capture_sim_ns']<=f['complete_sim_ns']<=f['release_sim_ns']):
            raise ValueError(f"Inconsistent timed MR3 frame {f['sequence']}")
        counted += START_NS<=f['wifi_admit_ns']<end_ns
    steps = step_load(frames,end_ns)
    return dict(timed_grid_admissions=counted,tick_ns=CLOCK_QUANTUM_NS,steps=len(steps),
                path_wall_ns=sum(t['path_wall_ns'] for t in steps),
                path_cpu_ns=sum(t['path_cpu_ns'] for t in steps),
                path_peak_wall_ns=max(t['path_wall_ns'] for t in steps),
                steps_over_10ms=sum(t['path_wall_ns']>CLOCK_QUANTUM_NS for t in steps),
                scope='Host thread CPU and monotonic wall time of CompactRadio submit/complete on grid '
                      'frames, grouped by R92 execution ticks. A 1x budget comparison, not a deadline guarantee.')
