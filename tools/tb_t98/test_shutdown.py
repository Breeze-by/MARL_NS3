"""Real Humble Launch event loop with idle processes only, in isolated tmpfs."""
import json
from pathlib import Path
import sys
import unittest

from . import test_gateway


class ShutdownTest(unittest.TestCase):
    def test_order_and_exit_codes(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_t98.test_shutdown import ShutdownTest; ShutdownTest().exercise()')

    def exercise(self):
        from launch import LaunchDescription, LaunchService
        from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
        from launch.event_handlers import OnProcessExit, OnProcessIO
        from launch.events import Shutdown
        from . import isolated_launch as scene

        root = Path('/tmp')
        worker = root/'endpoint.py'
        worker.write_text("""import os, signal, sys, time
key = ' '.join(sys.argv[1:3])
def finish(sig, frame):
    with open('/tmp/signals', 'a') as log:
        print(key, file=log)
    time.sleep(.025)
    sys.exit(7 if key == 'tb2 bt_navigator' else 0)
signal.signal(signal.SIGINT, finish)
if key == 'sim gzserver':
    os.mkfifo('/tmp/waffle-stop-42.fifo')
    print('ready', flush=True)
    with open('/tmp/waffle-stop-42.fifo', 'rb') as stream:
        assert stream.read(1) == b'S'
    with open('/tmp/signals', 'a') as log:
        print('native stop',file=log)
    finish(0,None)
print('ready', flush=True)
signal.pause()
""")
        scene.ENDPOINT = str(worker)
        (root/'network-gateway-production-exit.json').write_text(
            json.dumps(dict(case=str(root),session_id=42,actual_main_return_code=0)))
        def child(robot, name):
            return ExecuteProcess(cmd=[sys.executable, '-B', str(worker), robot, name])

        ports = child('sim','ports')
        order = scene.RELAY_EXIT_ORDER
        self.assertNotIn('static_transform_publisher',order)
        children = [child(r,n) for r in scene.ROBOT_DOMAINS for n in order]
        children.append(child('sim','gzserver'))
        ready, exits = set(), {}
        def on_output(event):
            ready.add(event.action)
            if len(ready) == len(children)+1:
                return [EmitEvent(event=Shutdown(reason='test',due_to_sigint=True))]

        def on_exit(event,context):
            key = ' '.join(event.cmd[3:5])
            exits[key] = event.returncode
            with (root/'signals').open('a') as log:
                print(key, 'exited', file=log)

        service = LaunchService(noninteractive=True)
        service.include_launch_description(LaunchDescription([
            *scene.orderly_shutdown(root,42,ports,server_last=True,exit_order=order),
            RegisterEventHandler(OnProcessIO(on_stdout=on_output)),
            RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
            ports, *children]))
        service.run()
        signals = (root/'signals').read_text().splitlines()
        self.assertEqual(signals[-5:], ['sim ports', 'sim ports exited', 'native stop',
                                         'sim gzserver', 'sim gzserver exited'])
        signals.remove('native stop')
        for r in scene.ROBOT_DOMAINS:
            self.assertEqual([k for k in signals if k.startswith(r+' ')],
                             [f'{r} {name}{suffix}' for name in order
                              for suffix in ('', ' exited')])
        self.assertEqual(exits, {k:(7 if k=='tb2 bt_navigator' else 0)
                                 for k in signals if not k.endswith(' exited')})
