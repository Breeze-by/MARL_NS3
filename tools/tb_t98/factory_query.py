#!/usr/bin/python3 -B
"""Time-bound only the existing read-only Waffle factory query."""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from xml.etree import ElementTree


GZ = '/usr/bin/gz'
TIMEOUT_S = 8
TRACE = 'startup-factory-query.jsonl'


def query(case, command, stdout, stderr):
    with (case/TRACE).open('x',buffering=1) as log:
        for number in (1,2):
            begin = time.monotonic_ns()
            child = subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
            try:
                started = time.monotonic_ns()
                group = os.getpgid(child.pid)
                timeout_ns = None
                try:
                    out, err = child.communicate(timeout=TIMEOUT_S)
                except subprocess.TimeoutExpired:
                    timeout_ns = time.monotonic_ns()
                    child.kill()
                    # Drain both pipes and reap the original PID before retry.
                    out, err = child.communicate()
            finally:
                if child.poll() is None:  # Launch canceled the wrapper.
                    child.kill()
                    child.wait()
            end = time.monotonic_ns()
            for suffix, data in [('stdout',out),('stderr',err)]:
                with (case/f'startup-factory-query-{number}.{suffix}').open('xb') as stream:
                    stream.write(data)
            timed_out = timeout_ns is not None and child.returncode == -signal.SIGKILL
            row = dict(attempt=number,wrapper_pid=os.getpid(),wrapper_group=os.getpgrp(),
                       command=child.args,pid=child.pid,group=group,timeout_s=TIMEOUT_S,
                       begin_ns=begin,started_ns=started,timeout_ns=timeout_ns,reaped_ns=end,
                       timed_out=timed_out,returncode=child.returncode,
                       stdout_bytes=len(out),stderr_bytes=len(err))
            log.write(json.dumps(row)+'\n')
            if not timed_out:
                # The launch fence examines only this live command's output.
                stdout.write(out)
                stderr.write(err)
                return child.returncode if child.returncode >= 0 else 128-child.returncode
    return 124


def verify(case, fence):
    """Supplement the original launch and first-token proof with the inner PIDs."""
    world = ElementTree.parse(case/'effective_world.sdf').find('world').attrib['name']
    args = ['model','-w',world,'-m','tb3','-i']
    rows = [json.loads(line) for line in (case/TRACE).read_text().splitlines()]
    if (not 1 <= len(rows) <= 2 or fence['world_name'] != world
            or fence['command'] != ['gz',*args] or fence['request'] != 'entity_info'
            or fence['model_name'] != 'tb3' or fence['response_model_name'] != 'tb3'
            or fence['returncode'] != 0 or fence['pid'] <= 0):
        raise ValueError('Unexpected factory fence or query count')
    previous = fence['started_monotonic_ns']
    pids = {fence['pid']}
    for number, row in enumerate(rows,1):
        if (row['attempt'] != number or row['command'] != [GZ,*args]
                or row['wrapper_pid'] != fence['pid'] or row['pid'] in pids or row['pid'] <= 0
                or row['group'] != row['wrapper_group'] or row['group'] != rows[0]['group']
                or row['timeout_s'] != TIMEOUT_S or not
                previous <= row['begin_ns'] <= row['started_ns'] <= row['reaped_ns'] <= fence['exited_monotonic_ns']):
            raise ValueError('Factory query PID, command or execution order mismatch')
        pids.add(row['pid'])
        previous = row['reaped_ns']
        if number < len(rows):
            if (not row['timed_out'] or row['returncode'] != -signal.SIGKILL
                    or not row['started_ns'] + TIMEOUT_S*1e9 <= row['timeout_ns'] <= row['reaped_ns']):
                raise ValueError('Second query without a timed-out, reaped predecessor')
        elif row['timed_out'] or row['timeout_ns'] is not None or row['returncode'] != 0:
            raise ValueError('No successful factory query')
        for suffix in ('stdout','stderr'):
            data = (case/f'startup-factory-query-{number}.{suffix}').read_bytes()
            if len(data) != row[suffix+'_bytes']:
                raise ValueError('Incomplete factory query output')
            if number == len(rows) and data != (case/f'startup-factory-fence.{suffix}').read_bytes():
                raise ValueError('Launch did not receive the final factory query output')
    if re.findall(r'^name: "([^"\n]+)"$', (case/'startup-factory-fence.stdout').read_text(), re.M) != ['tb3']:
        raise ValueError('Expected exactly the top-level tb3 model')
    return dict(wrapper_pid=fence['pid'],world=world,attempts=rows)


def main():
    args = sys.argv[1:]
    if len(args) != 6 or args[:2] != ['model','-w'] or args[3:] != ['-m','tb3','-i']:
        os.execv(GZ,[GZ,*args])

    def cancel(signum, frame):
        raise SystemExit(128+signum)

    signal.signal(signal.SIGTERM,cancel)
    return query(Path(os.environ['BASE01_RUN_DIR']),[GZ,*args],sys.stdout.buffer,sys.stderr.buffer)


if __name__ == '__main__':
    raise SystemExit(main())
