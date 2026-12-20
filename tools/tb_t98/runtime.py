"""Observer-side T98 stop request for a separately bound Waffle runner."""
from contextlib import contextmanager
import json
from pathlib import Path
import socket
import subprocess
import sys
from threading import Lock, Thread
import time
from unittest.mock import patch

from .gateway import HEADER
from .cadence import HQ_REVISION
from .motion import REVISION, motion_period_ns
from .thresholds import BUDGET_NS, START_NS, CentralThresholds, load_ready_reference


REPO = Path(__file__).resolve().parents[2]
PRODUCTION = str(REPO / 'net01e/followup01/production_gateway.py')
WRAPPER = str(Path(__file__).with_name('gateway.py'))


def flow95_errors(rows, owned, require_startup):
    """A local terminal alone cannot certify delivery of its controller request."""
    errors = []
    if require_startup and not any(row['kind'] == 'fixed_startup_initialized' for row in rows):
        errors.append('Missing flow 95 controller startup')
    requested = {(row['robot'], row['request_uuid']) for row in rows
                 if row['kind'] == 'rl_actual_nav2_goal_request'}
    observed = {(robot, uuid) for robot, goals in owned.items() for uuid in goals}
    observed.update((row['robot'], row['request_uuid']) for row in rows
                    if row['kind'] in ('rl_actual_nav2_goal_response', 'rl_actual_nav2_goal_result'))
    if observed - requested:
        errors.append(f'Missing flow 95 requests: {sorted(observed - requested)}')
    return errors


class Monitor:
    def __init__(self, ready):
        network = ready['network']
        if (ready['tb_t98']['id'] != 'central-quality-t98-v1' or ready['exp02']['phase'] != 'tb_compare'
                or ready['mode'] != 'autonomous' or ready['active_cancel_check'] or ready['stop_diagnostic']
                or not network['capture_central_map']
                or ready['sim_budget'] * 10**9 != BUDGET_NS):
            raise ValueError('T98 requires an approved Waffle exploration window')
        self.transport_args = []
        if 'transport' in ready['tb_t98']:
            from .transport import TRANSPORT, validate_transport
            validate_transport(ready)
            self.transport_args = ['--transport', TRANSPORT]
            if motion_period_ns(ready['tb_t98']):
                self.transport_args.extend(['--motion-revision', REVISION])
            if ready['tb_t98'].get('hq_revision') == HQ_REVISION:
                self.transport_args.extend(['--hq-revision', HQ_REVISION])
        elif not network['direct_reference']:
            raise ValueError('Only historical A0 may omit the transport selector')
        self.session = network['session_id']
        self.port_state = None
        self.directory = Path(ready['case_path'])
        self.judge = CentralThresholds(load_ready_reference(ready, REPO))
        self.lock = Lock()
        self.failure = self.hit = self.available_ns = self.bound = None
        self.last_seq = -1
        self.rx, self.tx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.reader = Thread(target=self._read, name='central-t98', daemon=True)
        self.reader.start()

    def watch_ports(self, observer):
        if self.transport_args:
            from std_msgs.msg import String
            from .ports import STATE

            def receive(message):
                self.port_state = json.loads(message.data)
                for robot, state in self.port_state['robots'].items():
                    issue = state['graph_issue']
                    if state.get('motion_fault') and self.failure is None:
                        self.failure = f'{robot} motion stopped: {state["motion_fault"]}'
                        observer.event('robot_motion_fault', detail=self.failure)
                    if issue is not None and self.failure is None:
                        self.failure = f'{robot} domain {state["domain"]}: {issue}'
                        observer.event('robot_port_graph_violation', detail=self.failure)

            observer.create_subscription(String, STATE, receive, 1)

    def critical_nodes(self, observer):
        if not self.transport_args:
            return {ns.rstrip('/')+'/'+name for name,ns in observer.get_node_names_and_namespaces()}
        from .transport import ROBOT_DOMAINS
        state = self.port_state
        checked = time.monotonic_ns()
        if (not state or state['session_id'] != self.session or state['sim_domain'] != 92
                or not 0 <= checked-state['monotonic_ns'] <= 2_000_000_000
                or {r:s['domain'] for r,s in state['robots'].items()} != ROBOT_DOMAINS):
            raise RuntimeError('Missing, stale or mismatched robot ports heartbeat')
        if self.failure:
            raise RuntimeError(self.failure)
        nodes = {n for r,s in state['robots'].items() for n in s['nodes'] if n.startswith(f'/{r}/')}
        observer.event('robot_ports_checked', state=state, checked_monotonic_ns=checked)
        return nodes

    @contextmanager
    def route_gateway(self):
        """Only the nested production Gateway gets the write descriptor."""
        popen = subprocess.Popen

        def launch(cmd, *args, **kwargs):
            if cmd[:3] != [sys.executable, '-B', PRODUCTION]:
                return popen(cmd, *args, **kwargs)
            if ('--capture-central-map' not in cmd
                    or cmd[cmd.index('--session-id') + 1] != str(self.session)
                    or cmd[cmd.index('--directory') + 1] != str(self.directory)):
                raise ValueError('Central capture and work order disagree')
            fd = self.tx.fileno()
            child = popen([*cmd[:2], WRAPPER, str(fd), *self.transport_args, *cmd[3:]],
                          *args, pass_fds=(fd,), **kwargs)
            self.tx.close()
            return child

        with self.tx, patch.object(subprocess, 'Popen', launch):
            yield

    def _read(self):
        try:
            with self.rx:
                while True:
                    packet, _, flags, _ = self.rx.recvmsg(1 << 20)
                    if not packet:
                        with self.lock:
                            if self.bound is None:
                                self.failure = 'Central capture mirror closed before the stop boundary'
                        return
                    if flags & socket.MSG_TRUNC:
                        raise ValueError('Truncated central capture')
                    seq, stamp = HEADER.unpack_from(packet)
                    if self.hit is not None or stamp > self.judge.deadline_ns:
                        continue
                    hit = self.judge.observe(seq, stamp, packet[HEADER.size:])
                    # No deserialization, geometry or I/O under the observer lock.
                    with self.lock:
                        self.last_seq = seq
                        if hit is not None:
                            self.hit, self.available_ns = hit, time.monotonic_ns()
        except Exception as exc:
            with self.lock:
                self.failure = f'Central capture failure: {exc!r}'

    def start(self, sim):
        # Only the sealed fixed-start profile is eligible. All earlier CDRs
        # have gone through the same last-baseline rule as the offline audit.
        if round(sim * 1e9) != START_NS:
            raise RuntimeError('Unexpected Waffle exploration start time')
        if self.failure:
            raise RuntimeError(self.failure)

    def poll(self, sim, wall_deadline):
        """Called after the original hazard, process and health gates."""
        now_ns = round(sim * 1e9)
        with self.lock:
            if self.failure:
                raise RuntimeError(self.failure)
            reached = self.hit is not None and self.hit['capture_node_sim_ns'] <= now_ns
            if reached or now_ns >= self.judge.deadline_ns:
                if time.monotonic() >= wall_deadline:
                    raise RuntimeError('Wall-clock budget exhausted during central observation')
                self.bound = dict(bound_sim_ns=now_ns, bound_monotonic_ns=time.monotonic_ns(),
                                  last_scored_seq_at_bound=self.last_seq)
            return reached

    def finish(self, result):
        """After original stop and gateway teardown, drain any in-budget tail."""
        self.tx.close()
        self.reader.join(timeout=2)
        if self.reader.is_alive():
            raise RuntimeError('Central capture mirror did not close')
        if result['error'] or not result['smoke_started']:
            return
        if self.failure or self.bound is None:
            raise RuntimeError(self.failure or 'No central stop boundary')
        summary = self.judge.summary()
        if self.judge.t98 is not None and self.available_ns is None:
            # Finalizing the baseline without any later sample can only
            # supply retrospective evidence, never a live stop request.
            self.available_ns = time.monotonic_ns()
        record = dict(session_id=self.session, start_sim_ns=self.judge.start_ns,
                      end_reason=result['end_reason'], t98_available_monotonic_ns=self.available_ns,
                      **self.bound, **summary)
        with (self.directory / 't98-online.json').open('x') as stream:
            json.dump(record, stream, indent=2, allow_nan=False)
