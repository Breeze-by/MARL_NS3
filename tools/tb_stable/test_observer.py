"""Real R92 observer in an isolated DDS graph. No Gazebo or robot process."""
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.tb_t98 import test_gateway
from . import native, observer


class ObserverTests(unittest.TestCase):
    def test_mounted_libraries_and_ordered_close(self):
        run = subprocess.run

        def mounted(cmd,**kwargs):
            for flag in ('--uid','--gid'):
                cmd[cmd.index(flag)+1] = '1000'
            for source,target in native.MOUNTS.items():
                pos = cmd.index('--chdir')
                cmd[pos:pos] = ['--ro-bind',native.ROOT/source,target]
            return run(cmd,**kwargs)

        with patch.object(subprocess,'run',mounted):
            test_gateway.GatewayTests.isolated('from tools.tb_stable.test_observer import ObserverTests; '
                                               'ObserverTests().exercise()')

    def check_endpoint(self):
        # Exercise the real nested user/mount namespaces and setpriv. The
        # child only loads Fast DDS and waits. No Nav2 or Gazebo process.
        from tools.tb_t98.transport import TRANSPORT
        case = Path('/tmp/endpoint-check/sample')
        ready = case.parent/'prepared/sample.tb1.json'
        ready.parent.mkdir(parents=True)
        ready.write_text(json.dumps(dict(tb_t98=dict(transport=TRANSPORT),
                                         network=dict(session_id=17),robot=dict(name='tb1'))))
        env = dict(os.environ,ROS_DOMAIN_ID='93',EXP02_READY=str(ready),BASE01_RUN_DIR=str(case))
        command = ['/usr/bin/python3','-B','/mnt/tools/tb_t98/endpoint.py','tb1',
                   '/usr/bin/python3','-B','-c',
                   'import ctypes,sys; lib=ctypes.CDLL("libfastrtps.so.2.6"); '
                   'print("ready",flush=True);sys.stdin.read()']
        with subprocess.Popen(command,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE) as child:
            self.assertEqual(child.stdout.readline(),b'ready\n')
            entries = Path(f'/proc/{child.pid}/maps').read_text().splitlines()
            print('Endpoint',native.mapping(entries,native.DDS))
        self.assertEqual(child.returncode,0)

    def exercise(self):
        import ctypes
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from nav_msgs.msg import Odometry
        import run_network_case
        from comparison_measurement import finish_source_observer
        from execution_profile import WALL_TRANSPORT_PROFILE_ID
        from tools.tb_t98 import secure_dds

        secure_dds.create(secure_dds.ROOT)
        os.environ.update(secure_dds.security_env(secure_dds.ROOT,92),
                          NET01_EXECUTION_PROFILE=WALL_TRANSPORT_PROFILE_ID,
                          NET01_SESSION_ID='17',NET01_RUNNER_WORK_DEADLINE_NS='1000000000000000',
                          NET01_HOST_HARD_DEADLINE_NS='2000000000000000',NET01_RUNNER_CLEANUP_WALL_S='60')
        self.check_endpoint()
        transport = ctypes.CDLL(native.MOUNTS[native.GAZEBO])
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        owner = observer.Lifetime()
        node = run_network_case.NetworkObserver(Path('/tmp'),peer_guard=True,diagnostic_timing=True)
        pub = node.create_publisher(Odometry,'/tb1/odom',10)
        for _ in range(3):
            pub.publish(Odometry())
        for _ in range(30):
            rclpy.spin_once(node,timeout_sec=.05)
            if node.counts.get('tb1/odom'):
                break
        self.assertEqual(len(node._comparison_take_trace.rows),1)
        self.assertIsNotNone(owner.executor._cb_iter)
        self.assertIs(run_network_case.observer,node)
        entries = Path('/proc/self/maps').read_text().splitlines()
        for artifact in native.MOUNTS:
            print('Observer',native.mapping(entries,artifact))
        finish_source_observer(node)
        del pub
        owner.close(node)
        del node
        owner.finish()
        self.assertIsNone(run_network_case.observer)
        rows = [json.loads(line) for line in (Path('/tmp')/observer.LOG).read_text().splitlines()]
        self.assertEqual(tuple(r['stage'] for r in rows),observer.STAGES)
        print('Observer native thread counts:',[len(r['tids']) for r in rows])

    def test_overlay_and_evidence(self):
        with TemporaryDirectory() as tmp:
            task = Path(tmp)
            runner = task/'t98-runner.py'
            runner.write_text((Path(__file__).resolve().parents[2]/'workspace/gz01/run_case.py').read_text())
            observer.overlay(task,runner)
            compile(runner.read_text(),str(runner),'exec')
            case = task/'w1f1a2'
            case.mkdir()
            (task/'ready').mkdir()
            (task/'ready/w1f1a2.json').write_text(json.dumps(
                dict(network=dict(session_id=17),case_relative_phase='local-runs/t/w1f1a2')))
            owner = dict(case='/mnt/local-runs/t/w1f1a2',pid=2)
            (task/'w1f1a2.owned-runner.json').write_text(json.dumps(owner))
            (task/'w1f1a2.display.json').write_text(json.dumps(
                dict(runner_pid=2,runner_exit=0,runner_ns=1,cleanup_ns=9)))
            rows = [dict(owner,session=17,monotonic_ns=i,stage=stage,tids=[2])
                    for i,stage in enumerate(observer.STAGES,2)]
            path = case/observer.LOG
            path.write_text('\n'.join(map(json.dumps,rows)))
            self.assertEqual(observer.verify(case),rows)
            rows[-1]['session'] += 1
            path.write_text('\n'.join(map(json.dumps,rows)))
            with self.assertRaises(ValueError):
                observer.verify(case)
