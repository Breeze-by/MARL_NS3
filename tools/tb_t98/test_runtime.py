"""Offline callback and stop-boundary tests. No launch, ROS node or service."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from tools.tb_t98 import gateway, runtime


ARCHIVE = runtime.REPO / 'local-runs/tbfinal16'
CAPTURE = ARCHIVE / 'b3f1a1/central-map-capture'


class MonitorTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name)
        ready = json.loads((ARCHIVE / 'ready/b3f1a1.json').read_text())
        self.profile = ready['network']['execution_profile']
        ready.update(case_path=directory.name, tb_t98=dict(id='central-quality-t98-v1'))
        self.monitor = runtime.Monitor(ready)
        self.addCleanup(self.monitor.reader.join, 2)
        self.addCleanup(self.monitor.tx.close)
        self.monitor.start(20.)

    def send(self, seq, stamp, filename):
        self.monitor.tx.sendmsg([gateway.HEADER.pack(seq, stamp), (CAPTURE / filename).read_bytes()])

    def wait_for(self, seq):
        deadline = time.monotonic() + 2
        while self.monitor.last_seq < seq:
            self.assertIsNone(self.monitor.failure)
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.001)

    def finish(self, reason):
        self.monitor.finish(dict(error=None, smoke_started=True, end_reason=reason))
        return json.loads((self.path / 't98-online.json').read_text())

    def test_gateway_and_early_stop(self):
        import gateway as original_gateway
        import run_network_case as network
        from comparison_direct_gateway import ComparisonDirectReferenceGateway as Direct

        monitor = self.monitor
        node = SimpleNamespace(comparison_measurement=True, central_capture_side='R',
                               central_capture_domain=92, central_map_captures=[], gz=0)

        def callback_only(*, gateway_factory):
            self.assertEqual(sys.argv[0], runtime.PRODUCTION)
            self.assertEqual(sys.modules['production_gateway'].__file__, runtime.PRODUCTION)
            self.assertEqual(Path(original_gateway.__file__), runtime.REPO / 'net01/gateway.py')
            # Two original central CDRs, first T95 then first T98, in a fresh sequence.
            for seq, (filename, stamp) in enumerate((('000086.cdr', 36_920_000_000),
                                                    ('000140.cdr', 59_420_000_000))):
                body = (CAPTURE / filename).read_bytes()
                Direct.retain_central_map(node, body, dict(capture_node_sim_ns=stamp))
                self.assertIs(node.central_map_captures[seq][0], body)
                self.wait_for(seq)
                self.assertFalse(monitor.poll(stamp / 1e9 - .01, float('inf')))
                self.assertEqual(monitor.poll(stamp / 1e9, float('inf')), bool(seq))
            return 0

        def fake_popen(argv, **kwargs):
            if argv[0] == 'ros2':
                self.assertEqual(kwargs, dict(start_new_session=True))
                return
            self.assertEqual(argv[:3], [sys.executable, '-B', runtime.WRAPPER])
            fd, = kwargs['pass_fds']
            self.assertEqual(str(fd), argv[3])
            with (kwargs['stdout'], patch.object(sys, 'argv', [argv[2], str(os.dup(fd)), *argv[4:]]),
                  patch.object(sys, 'path', sys.path.copy()),
                  patch.object(original_gateway, 'main', callback_only),
                  patch.object(Direct, 'retain_central_map', Direct.retain_central_map)):
                self.assertEqual(gateway.main(), 0)
            return SimpleNamespace(pid=1)

        observer = SimpleNamespace(directory=self.path, direct_reference=True, controlled_time=True)
        env = dict(NET01_DIRECT_REFERENCE='1', NET01_RAW_DESTINATION='1', NET01_MODE='A',
                   NET01_SOCKET='unused', NET01_SESSION_ID=str(monitor.session), NET01_CONTROL_TRACE='1',
                   NET01_CAPTURE_CENTRAL_MAP='1', NET01_EXECUTION_PROFILE=self.profile,
                   NET01_CONTROLLER_EXIT_ADAPTER='net01e-graceful-v1')
        # The outer Popen is a namespace, the nested network adapter uses the real module.
        runner = SimpleNamespace(Popen=network.popen)
        with (patch.dict(os.environ, env), patch.object(network, 'observer', observer),
              patch.object(network, 'gateway', None), patch.object(network.original, 'record_process'),
              patch.object(subprocess, 'Popen', fake_popen)):
            with monitor.route_gateway():
                runner.Popen(['ros2', 'launch', str(runtime.REPO / 'workspace/gz01/scene_launch.py')],
                             start_new_session=True)
            self.assertIs(subprocess.Popen, fake_popen)
        row = self.finish('t98_reached')
        self.assertEqual((row['T95_s'], row['T98_s'], row['bound_sim_ns']), (16.92,39.42,59_420_000_000))
        self.assertLessEqual(row['t98_available_monotonic_ns'], row['bound_monotonic_ns'])

    def test_budget_drains_same_stamp_without_backdating_stop(self):
        self.assertFalse(self.monitor.poll(140., float('inf')))
        self.send(0, 140_000_000_000, '000140.cdr')
        row = self.finish('simulation_budget')
        self.assertEqual(row['T98_s'], 120.)
        self.assertGreaterEqual(row['t98_available_monotonic_ns'], row['bound_monotonic_ns'])

    def test_post_budget_cdr_excluded(self):
        self.send(0, 140_000_000_000, '000086.cdr')
        self.wait_for(0)
        self.assertFalse(self.monitor.poll(140., float('inf')))
        self.send(1, 140_000_000_001, '000140.cdr')
        row = self.finish('simulation_budget')
        self.assertEqual((row['T95_s'], row['T98_s']), (120., None))
        self.assertEqual(row['status'], 'not_reached_within_budget')

    def test_wall_limit_wins_even_with_live_hit(self):
        self.send(0, 59_420_000_000, '000140.cdr')
        self.wait_for(0)
        with self.assertRaisesRegex(RuntimeError, 'Wall-clock'):
            self.monitor.poll(59.42, 0)

    def test_early_eof_is_a_fault(self):
        self.monitor.tx.close()
        self.monitor.reader.join(2)
        with self.assertRaisesRegex(RuntimeError, 'closed before'):
            self.monitor.poll(22., float('inf'))

    def test_gateway_selector_requires_d0(self):
        from .transport import ROBOT_DOMAINS, TRANSPORT
        ready = json.loads((ARCHIVE / 'ready/b3f1a1.json').read_text())
        ready.update(case_path=str(self.path), tb_t98=dict(id='central-quality-t98-v1', transport=TRANSPORT,
                                                          robot_domains=ROBOT_DOMAINS))
        with self.assertRaisesRegex(ValueError, 'D0'):
            runtime.Monitor(ready)
        ready['network'].update(direct_reference=False, comparison_condition='A1',
                                ros_delay=dict(condition='D0', one_way_wall_ms=0))
        monitor = runtime.Monitor(ready)
        with patch.object(subprocess, 'Popen') as launch, monitor.route_gateway():
            subprocess.Popen([sys.executable, '-B', runtime.PRODUCTION, '--capture-central-map',
                              '--session-id', str(monitor.session), '--directory', str(self.path)])
            self.assertEqual(launch.call_args.args[0][4:6], ['--transport', TRANSPORT])
        monitor.reader.join(2)

    def test_stop_waits_for_flow95(self):
        rows = [dict(kind='fixed_startup_initialized')]
        owned = {'tb2': {'goal'}}
        self.assertTrue(runtime.flow95_errors(rows, owned, True))
        rows.append(dict(kind='rl_actual_nav2_goal_request', robot='tb2', request_uuid='goal'))
        self.assertFalse(runtime.flow95_errors(rows, owned, True))
        self.assertTrue(runtime.flow95_errors(rows[1:], owned, True))

    def test_ports_heartbeat(self):
        from .transport import ROBOT_DOMAINS, TRANSPORT
        listeners = {}
        observer = SimpleNamespace(get_node_names_and_namespaces=lambda:[('legacy','/tb1')],
            event=lambda *a,**k:None,
            create_subscription=lambda typ,topic,callback,depth:listeners.update({topic:callback}))
        monitor = self.monitor
        self.assertEqual(monitor.critical_nodes(observer),{'/tb1/legacy'})
        monitor.transport_args = ['--transport',TRANSPORT]
        monitor.watch_ports(observer)
        with self.assertRaisesRegex(RuntimeError,'heartbeat'):
            monitor.critical_nodes(observer)
        robots = {r:dict(domain=d,nodes=[f'/{r}/slam_toolbox'],graph_issue=None)
                  for r,d in ROBOT_DOMAINS.items()}
        robots['tb1']['nodes'].append('/tb2/planner_server')
        state = dict(robots=robots,session_id=monitor.session,sim_domain=92,monotonic_ns=time.monotonic_ns())
        receive = listeners['/net01/robot_ports_state']
        receive(SimpleNamespace(data=json.dumps(state)))
        self.assertEqual(monitor.critical_nodes(observer),{f'/{r}/slam_toolbox' for r in ROBOT_DOMAINS})
        for change in (dict(session_id=monitor.session+1),dict(monotonic_ns=time.monotonic_ns()-2_000_000_001),
                       dict(robots=dict(robots,tb3=robots['tb1']))):
            receive(SimpleNamespace(data=json.dumps(dict(state,**change))))
            with self.assertRaisesRegex(RuntimeError,'heartbeat'):
                monitor.critical_nodes(observer)
        robots['tb3']['graph_issue'] = 'cross-robot endpoint /tb2/map'
        receive(SimpleNamespace(data=json.dumps(state)))
        with self.assertRaisesRegex(RuntimeError,'tb3 domain 95: cross-robot'):
            monitor.poll(22.,float('inf'))


if __name__ == '__main__':
    unittest.main()
