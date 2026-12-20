"""Display allocation and teardown only. No Gazebo, ROS graph or simulation."""
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from . import display_boot as display


class DisplayTests(unittest.TestCase):
    def test_isolated_servers(self):
        # Both X servers live in private network, IPC and /tmp namespaces.
        repo = Path(__file__).resolve().parents[2]
        base = repo.parents[1]/'base-01-econ/isolation/rootfs'
        subprocess.run(['bwrap','--unshare-user','--uid','0','--gid','0','--die-with-parent',
                        '--unshare-net','--unshare-ipc','--unshare-pid','--ro-bind',base,'/',
                        '--tmpfs','/tmp','--tmpfs','/root','--dev','/dev','--proc','/proc',
                        '--ro-bind',repo,'/mnt','--chdir','/mnt','/usr/bin/env','-i',
                        'PATH=/usr/bin:/bin','HOME=/root','LANG=C.UTF-8','/usr/bin/python3','-B','-c',
                        'from tools.tb_t98.test_display_boot import DisplayTests; DisplayTests().exercise()'],
                       check=True,timeout=20)

    def exercise(self):
        # Reserve the first free display. The boot must independently obtain a
        # second display and leave this unrelated process running.
        rx, tx = os.pipe()
        with os.fdopen(rx,'rb',buffering=0) as pipe, socket.socket(socket.AF_UNIX) as occupied:
            # Reproduce another mount namespace's X11 listener: an abstract
            # socket in this network namespace, no local X0 path or lock.
            occupied.bind('\0/tmp/.X11-unix/X0')
            occupied.listen()
            self.assertFalse(Path('/tmp/.X11-unix/X0').exists())
            with os.fdopen(tx,'wb'):
                other = subprocess.Popen([display.XVFB,'-displayfd',str(tx),*display.ORIGINAL[2:]],
                                         pass_fds=(tx,))
            try:
                self.assertTrue(select.select([pipe],[],[],5)[0])
                other_display = ':'+pipe.read(32).decode().strip()
                self.assertNotEqual(other_display,':0')
                case = Path('/tmp/test')
                ready = '/tmp/test-ready.json'
                Path('/tmp/runner.py').write_text(
                    'import json, os\n'
                    'print(json.dumps([os.environ["DISPLAY"], os.environ["ROS_DOMAIN_ID"]]))\n')
                boot = SimpleNamespace(subprocess=subprocess)

                def main():
                    with Path('/tmp/test.xvfb.log').open('x') as log:
                        x = boot.subprocess.Popen(display.ORIGINAL,stdout=log,stderr=subprocess.STDOUT)
                        try:
                            command = [sys.executable,'-B',display.RUNNER,'--ready',ready]
                            p = boot.subprocess.Popen(command,stdout=subprocess.PIPE,start_new_session=True)
                            env = json.loads(p.communicate(timeout=3)[0])
                            self.assertEqual(env[1],'92')
                            self.assertNotEqual(env[0],other_display)
                            self.assertNotEqual(env[0],':0')
                            with socket.socket(socket.AF_UNIX) as client:
                                client.settimeout(1)
                                client.connect('\0/tmp/.X11-unix/X'+env[0][1:])
                                peer = client.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12)
                                self.assertEqual(struct.unpack('3i',peer)[0],x.pid)
                            self.assertEqual(os.environ['DISPLAY'],':92')
                            self.assertIsNone(x.poll())
                            self.assertEqual(p.returncode,0)
                            Path('/tmp/test.owned-runner.json').write_text(
                                json.dumps(dict(pid=p.pid,case=str(case))))
                            Path('/tmp/test.admission-used.json').write_text(
                                json.dumps(dict(ready_path=ready,case=str(case))))
                            Path('/tmp/test.boot-exit.json').write_text(json.dumps(dict(native_exit=0)))
                        finally:
                            x.terminate()
                            x.wait(timeout=3)
                    return 0

                boot.main = main
                with (patch.object(display,'RUNNER','/tmp/runner.py'),
                      patch.dict(os.environ,DISPLAY=':92',ROS_DOMAIN_ID='92',GZ01_CASE=str(case))):
                    self.assertEqual(display.run(boot),0)
                    self.assertIs(boot.subprocess,subprocess)
                    record = display.verify(case)
                    self.assertIsNone(other.poll())
                    self.assertNotEqual(other.pid,record['pid'])
                    record['runner_display'] = other_display
                    Path('/tmp/test.display.json').write_text(json.dumps(record))
                    with self.assertRaises(ValueError):
                        display.verify(case)
            finally:
                other.terminate()
                other.wait(timeout=3)

    def test_failure_before_runner(self):
        for program, error in [('exit(1)',RuntimeError),('import time; time.sleep(3)',TimeoutError)]:
            with self.subTest(program=program), TemporaryDirectory() as tmp:
                executable = Path(tmp)/'server'
                executable.write_text('#!/usr/bin/python3 -B\n'+program+'\n')
                executable.chmod(0o700)
                boot = SimpleNamespace(subprocess=subprocess)
                def main():
                    boot.subprocess.Popen(display.ORIGINAL)
                    self.fail('Runner attempted before display readiness')
                boot.main = main
                with (patch.dict(os.environ,GZ01_CASE=tmp+'/case'),
                      patch.multiple(display,XVFB=str(executable),READY_S=.25),
                      self.assertRaises(error)):
                    display.run(boot)
                record = json.loads((Path(tmp)/'case.display.json').read_text())
                self.assertNotIn('runner_pid',record)
                self.assertIsNotNone(record['returncode'])
                with self.assertRaises(ChildProcessError):
                    os.waitpid(record['pid'],os.WNOHANG)
