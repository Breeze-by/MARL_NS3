"""Run the reviewed boot in this PID with a server-assigned Xvfb display."""
import json
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch


BOOT = '/mnt/net01/boot_network.py'
RUNNER = '/mnt/net01/run_network_case.py'
ORIGINAL = ['Xvfb',':92','-screen','0','1280x800x24','-nolisten','tcp']
XVFB = '/usr/bin/Xvfb'
READY_S = 5


class DisplayProcess(subprocess.Popen):
    """Observe the existing owner's cleanup without looking up any other PID."""
    def terminate(self):
        self.alive_at_cleanup = self.poll() is None
        self.cleanup_ns = time.monotonic_ns()
        super().terminate()


def run(boot):
    server = None
    runner = None
    record = {}

    def popen(args, **kwargs):
        nonlocal server, runner
        if args == ORIGINAL:
            if server is not None:
                raise RuntimeError('Repeated Xvfb startup')
            record.update(case=os.environ['GZ01_CASE'],boot_pid=os.getpid(),
                          requested=args,begin_ns=time.monotonic_ns())
            read_fd, write_fd = os.pipe()
            with os.fdopen(read_fd,'rb',buffering=0) as pipe:
                with os.fdopen(write_fd,'wb'):
                    command = [XVFB,'-displayfd',str(write_fd),*args[2:]]
                    record.update(command=command)
                    server = DisplayProcess(command,pass_fds=(write_fd,),**kwargs)
                    record.update(pid=server.pid)
                # Xvfb writes a decimal display number and newline after
                # binding its own listeners. Never fall back to the old :92.
                if not select.select([pipe],[],[],READY_S)[0]:
                    raise TimeoutError('Xvfb did not announce its display in time')
                reply = pipe.read(32)
                if not re.fullmatch(rb'[0-9]+\n',reply) or server.poll() is not None:
                    raise RuntimeError('Xvfb failed before display readiness')
                record.update(display=':'+reply[:-1].decode(),ready_ns=time.monotonic_ns())
            return server
        if args[:3] == [sys.executable,'-B',RUNNER]:
            if server is None or server.poll() is not None:
                raise RuntimeError('No live case display before runner launch')
            kwargs['env'] = dict(os.environ,DISPLAY=record['display'])
            runner = subprocess.Popen(args,**kwargs)
            record.update(runner_pid=runner.pid,runner_command=args,runner_ns=time.monotonic_ns(),
                          runner_display=kwargs['env']['DISPLAY'],domain=kwargs['env']['ROS_DOMAIN_ID'])
            return runner
        return subprocess.Popen(args,**kwargs)

    # Only this module sees the replacement. The original admission, hashes,
    # runner arguments, session, timeouts and shutdown paths stay in charge.
    scoped = SimpleNamespace(Popen=popen,STDOUT=subprocess.STDOUT,TimeoutExpired=subprocess.TimeoutExpired)
    try:
        with patch.object(boot,'subprocess',scoped):
            return boot.main()
    finally:
        if server is not None:
            if server.poll() is None:
                # Readiness failed before Popen returned to the boot owner.
                server.terminate()
                try:
                    server.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()
            record.update(returncode=server.returncode,reaped_ns=time.monotonic_ns(),
                          alive_at_cleanup=getattr(server,'alive_at_cleanup',False),
                          cleanup_ns=getattr(server,'cleanup_ns',None))
        if runner is not None:
            record.update(runner_exit=runner.returncode)
        if record:
            case = Path(record['case'])
            with case.with_name(case.name+'.display.json').open('x') as stream:
                json.dump(record,stream,indent=2)


def verify(case):
    def load(suffix):
        return json.loads(case.with_name(case.name+'.'+suffix+'.json').read_text())

    row = load('display')
    used, owner, result = load('admission-used'), load('owned-runner'), load('boot-exit')
    cmd = row['command']
    if (row['case'] != used['case'] or row['case'] != owner['case']
            or row['requested'] != ORIGINAL or cmd[:2] != [XVFB,'-displayfd']
            or not cmd[2].isdigit() or int(cmd[2]) < 3 or cmd[3:] != ORIGINAL[2:]
            or not re.fullmatch(r':[0-9]+',row['display']) or row['runner_display'] != row['display']
            or row['domain'] != '92' or row['runner_pid'] != owner['pid']
            or row['runner_command'][1:] != ['-B',RUNNER,'--ready',used['ready_path']]
            or row['runner_exit'] != result['native_exit']
            or len({row['pid'],row['runner_pid'],row['boot_pid']}) != 3
            or not row['alive_at_cleanup'] or row['returncode'] not in (0,-signal.SIGTERM)
            or not row['begin_ns'] <= row['ready_ns'] <= row['runner_ns'] <= row['cleanup_ns'] <= row['reaped_ns']):
        raise ValueError('Missing, failed or mismatched case-owned Xvfb')
    return row


def main():
    if sys.argv[1:2] != [BOOT]:
        raise ValueError('Expected the original NET boot entry')
    sys.argv.pop(0)
    sys.path[0] = str(Path(BOOT).parent)
    import boot_network
    return run(boot_network)


if __name__ == '__main__':
    raise SystemExit(main())
