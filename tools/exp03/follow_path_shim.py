#!/usr/bin/python3
"""Run the original EXP-02 shell shim with one bound FollowPath entry substitution."""

import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import _exp02_runtime as baseline


BOOT = '/mnt/net01/boot_network.py'
BRIDGE = '/mnt/tools/exp03/follow_path_runtime.py'


def execute(binary, command):
    if binary == '/usr/bin/bwrap' and BOOT in command:
        ready = json.loads(Path(os.environ['EXP02_HOST_READY']).read_text())
        selected = ready['exp03_follow_path']
        if selected['version'] != 'exp03-follow-path-runtime-v1' or selected['entry'] != BRIDGE[5:]:
            raise ValueError('Unexpected FollowPath runtime in the sealed READY')
        index = command.index(BOOT)
        command[index:index + 1] = [BRIDGE, BOOT]
    return os.execv(binary, command)


if __name__ == '__main__':
    baseline.os = SimpleNamespace(environ=os.environ, execv=execute)
    baseline.main()
