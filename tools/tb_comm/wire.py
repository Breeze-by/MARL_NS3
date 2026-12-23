"""Study-only MR3 admission timing on the observed R92 simulation clock."""
from collections import Counter
import hashlib
import json
from pathlib import Path
from random import Random
import statistics
import sys
from unittest.mock import patch

if __name__ == '__main__':
    sys.path.insert(1, str(Path(__file__).resolve().parents[2]))

from tools.tb_t98 import gateway
from tools.tb_t98.motion import START_NS, END_NS, CLOCK_QUANTUM_NS as TICK
from tools.tb_t98.transport import TRANSPORT


NS = 1_000_000_000
ARMS = ('d0','d1','d2','d3','d4','d5','j1','j2','l1','l2')
FLOWS = {21:'maps',41:'maps',61:'maps',34:'plans',54:'plans',74:'plans'}
PERIOD = 320  # 3.2 simulation seconds at the sealed 10 ms physical step.


def profile(arm, seed):
    if arm not in ARMS:
        raise ValueError(f'Unknown treatment {arm}')
    return dict(arm=arm, seed=seed, clock='R92 simulation', start_s=20, deadline_s=140,
                delay_s=int(arm[1])/10 if arm.startswith('d') else 0.3,
                jitter_amplitude_s={'j1':0.1,'j2':0.2}.get(arm,0),
                jitter_period_s=3.2, jitter_phase_s=(seed%PERIOD)/100, quantum_s=0.01,
                loss_probability={'l1':0.1,'l2':0.3}.get(arm,0), loss_flows=sorted(FLOWS),
                loss_stage='after MR3 TCP decode, before central DDS publication',
                supervision_flows=[89,95], tail_s=1)


def delay_ticks(config, sim_ns):
    """The triangle is time-correlated so FIFO due times never decrease."""
    phase = (sim_ns//TICK + config['seed']) % PERIOD
    offset = PERIOD//4 - abs(phase - PERIOD//2)
    return round(config['delay_s']*100) + round(offset*round(config['jitter_amplitude_s']*100)/(PERIOD//4))


def schedule(config, sim_ns, stop_ns):
    if sim_ns < START_NS:
        return 'preflight', 0
    if sim_ns < stop_ns:
        return 'active', delay_ticks(config,sim_ns)*TICK
    # Do not bunch up 0.5 s of periodic samples on the first shutdown tick.
    # The taper applies to NEW frames only. In-flight deadlines are immutable.
    if sim_ns < stop_ns+NS:
        return 'tail', round(delay_ticks(config,stop_ns)*(stop_ns+NS-sim_ns)/NS)*TICK
    return 'poststop', 0


def eraser(config):
    streams = {k:Random(config['seed']*100+k) for k in FLOWS}

    def drop(row):
        return (row['comm_phase']=='active' and row['flow'] in streams and
                streams[row['flow']].random() < config['loss_probability'])
    return drop


class SimulationHold:
    """Keep the D0 queue, sequence and socket retries. Gate its first TCP send."""
    def __init__(self, queue, config, directory):
        self.config = config
        self.marker = directory/'t98-stop-request.json'
        self.stop_ns = END_NS
        self.last_tick = None
        self.admit_frame = queue.admit
        self.rows = queue.rows
        self.release = queue.release_due
        self.send = queue.tcp.transfer
        queue.admit = self.admit
        queue.release_due = self.release_due
        queue.tcp.transfer = self.transfer

    def admit(self, frame, capture_ns, sim_ns):
        if sim_ns != self.last_tick:
            self.last_tick = sim_ns
            if START_NS <= sim_ns < self.stop_ns and self.marker.exists() and self.marker.stat().st_size:
                # The runner creates this one-shot request only after its T98 stop decision.
                bound = json.loads(self.marker.read_bytes())['bound_ns']
                if bound <= sim_ns:
                    self.stop_ns = sim_ns
            self.phase, self.hold_ns = schedule(self.config,sim_ns,self.stop_ns)
        self.admit_frame(frame,capture_ns,sim_ns)
        self.rows[-1].update(comm_phase=self.phase,comm_due_sim_ns=sim_ns+self.hold_ns)

    def release_due(self, now_ns, sim_ns, phase):
        self.tick = sim_ns
        self.closing = phase == 'closing_drain'
        return self.release(now_ns,sim_ns,phase)

    def transfer(self, packet, row):
        if self.tick < row['comm_due_sim_ns']:
            if self.closing:
                raise ValueError('Gateway closing with undeliverable simulation-time frames')
            return None
        row.setdefault('comm_first_attempt_sim_ns',self.tick)
        return self.send(packet,row)


def study_gateway(base, config):
    class StudyGateway(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args,**kwargs)
            SimulationHold(self.delay_queue, config, self.directory)
            self.record('tb_comm_profile', profile=config)

        def install_wires(self):
            super().install_wires()
            central = self.wires['C']
            publish = central.receive
            drop = eraser(config)

            def receive(meta, cdr, rpc_id):
                row = self.delay_queue.rows[meta['native_id']-1]
                if drop(row):
                    # The TCP receive is still audited. Mark the decoded CDR
                    # just like RawDestinationTopicWire, with no DDS publish.
                    row['comm_drop_cdr_sha256'] = hashlib.sha256(cdr).hexdigest()
                    return
                return publish(meta,cdr,rpc_id)
            central.receive = receive

    return StudyGateway


def install(arm, seed):
    from tools.tb_t98 import runtime

    config = profile(arm,seed)
    initialize = runtime.Monitor.__init__

    def initialize_study(self, ready):
        if (ready['tb_comm'] != config or ready['fixed_seeds']['physics_seed'] != seed
                or ready['tb_t98']['transport'] != TRANSPORT):
            raise ValueError('Simulation treatment differs from sealed work order')
        initialize(self,ready)
        self.transport_args[:0] = ['--tb-comm',arm,str(seed)]

    runtime.WRAPPER = str(Path(__file__).resolve())
    runtime.Monitor.__init__ = initialize_study


def main():
    from tools.tb_comm import limits

    if sys.argv[2:3] != ['--tb-comm'] or sys.argv[5:7] != ['--transport',TRANSPORT]:
        raise ValueError('Expected the isolated MR3 study gateway')
    config = profile(sys.argv[3],int(sys.argv[4]))
    del sys.argv[2:5]
    limits.install_gateway()
    original = gateway.d0_gateway
    with patch.object(gateway,'d0_gateway',lambda *args:study_gateway(original(*args),config)):
        return gateway.main()


def surviving_topics(log, queue, config):
    """Check planned erasures separately. Keep all TCP and source evidence intact."""
    drop = eraser(config)
    erased = {}
    for frame in queue['frames']:
        expected = drop(frame)
        if expected != ('comm_drop_cdr_sha256' in frame):
            raise ValueError(f"Map/plan erasure differs from seed at frame {frame['sequence']}")
        if expected:
            erased[frame['sequence']] = frame
    if not erased:
        return log,queue
    src = log['topics']['R']
    survivors = []
    checked = set()
    for row in src['captured']:
        seq = row.get('direct_native_id')
        if seq not in erased or row['endpoint_capture_monotonic_ns'] >= queue['close']['begin_monotonic_ns']:
            survivors.append(row)
            continue
        f = erased[seq]
        topic = f"/tb{f['sender']}/" + ('map' if f['flow']%20==1 else 'plan')
        if (seq in checked or row['source_topic']!=topic or row['flow']!=f['flow']
                or row['bytes']!=f['bytes'] or row['cdr_sha256']!=f['comm_drop_cdr_sha256']):
            raise ValueError('Dropped CDR does not match its actual source')
        checked.add(seq)
    if checked!=erased.keys() or any(d['native_id'] in erased for d in log['topics']['C']['delivered']):
        raise ValueError('Missing drop witness or erased frame published')
    topics = dict(log['topics'],R=dict(src,captured=survivors))
    frames = [f for f in queue['frames'] if f['sequence'] not in erased]
    return dict(log,topics=topics),dict(queue,frames=frames)


def install_audit(arm, seed):
    from tools.tb_t98 import gateway_audit

    config = profile(arm,seed)
    original = gateway_audit.check_topics

    def check(log, queue, case, with_identity=False):
        record, = gateway_audit.records(log,'tb_comm_profile')
        if record['profile'] != config:
            raise ValueError('Gateway study profile differs from work order')
        return original(*surviving_topics(log,queue,config),case,with_identity)
    gateway_audit.check_topics = check


def distribution(values):
    if not values:
        return dict(n=0)
    data = sorted(values)
    n = len(data)
    return dict(n=n,mean=statistics.fmean(data)/NS,stdev=statistics.pstdev(data)/NS,
                p50=data[(50*n-1)//100]/NS,p95=data[(95*n-1)//100]/NS,
                min=data[0]/NS,max=data[-1]/NS)


def timing(rows, config, end_ns):
    """Replay on R92 ticks. A frame spanning the stop is not an in-window receipt."""
    drop = eraser(config)
    loss = {k:dict(eligible=0,dropped=0) for k in ('maps','plans')}
    observed, planned = [], []
    phases, flows = Counter(), Counter()
    stop_ns = END_NS
    last_capture = last_release = 0
    for seq, row in enumerate(rows,1):
        capture, release = row['capture_sim_ns'], row['release_sim_ns']
        if row['comm_phase']=='tail' and stop_ns==END_NS and capture < END_NS:
            if capture < end_ns:
                raise ValueError('Premature deactivation during autonomy')
            stop_ns = capture
        phase, ns = schedule(config,capture,stop_ns)
        due = capture+ns
        erased = 'comm_drop_cdr_sha256' in row
        if (row['sequence']!=seq or row['comm_phase']!=phase or row['comm_due_sim_ns']!=due
                or not last_capture<=capture<=due<=row['comm_first_attempt_sim_ns']<=release
                or last_release>release or erased!=drop(row)):
            raise ValueError(f'Incorrect MR3 simulation timing or erasure at {seq}')
        last_capture, last_release = capture, release
        flow = row['flow']
        flows[str(flow)] += 1
        if capture < START_NS:
            phases['preflight'] += 1
        elif capture >= end_ns:
            phases['after_end_'+phase] += 1
        elif release >= end_ns:
            phases['cross_end'] += 1
        else:
            phases['in_window'] += 1
            observed.append(release-capture)
            planned.append(ns)
            if flow in FLOWS:
                sample = loss[FLOWS[flow]]
                sample['eligible'] += 1
                sample['dropped'] += int(erased)
    if not observed or (end_ns < END_NS and stop_ns==END_NS):
        raise ValueError('Missing active samples or T98 intervention boundary')
    return dict(frames=len(rows), in_window=len(observed), cross_end=phases['cross_end'],
                phases=phases, stop_effective_sim_ns=stop_ns, flows=flows, loss=loss,
                delay_s=distribution(observed), scheduled_s=distribution(planned),
                scope='R92 capture and release both in [G20,actual end), all MR3 incl. 89/95. '
                      'Delay ends at TCP release. Loss is before C91 publication.')


def verify(case, arm, seed):
    case = Path(case)
    audit = json.loads((case.parent/'audit'/f'{case.name}.json').read_bytes())
    queue = json.loads((case/'ros-delay-queue.json').read_bytes())
    if audit['case']!=case.name or queue['close']['admitted_frames_pending']!=0:
        raise ValueError('Expected closed, audited MR3 work order')
    stats = timing(queue['frames'],profile(arm,seed),round(audit['actual_window']['end']*NS))
    if stats['flows']!=audit['gateway']['frames_by_flow']:
        raise ValueError('MR3 population differs from the original gateway audit')
    return stats


if __name__ == '__main__':
    raise SystemExit(main())
