#!/usr/bin/python3
"""Dispatch EXP-02 at the two previously admitted stage-v2 launcher seams."""

import hashlib
import json
import os
from pathlib import Path
import shlex
import sys


def load(path):
    return json.loads(path.read_text())


def main():
    name = Path(sys.argv[0]).name
    argv = sys.argv[1:]
    if name == 'bwrap':
        binary = '/usr/bin/bwrap'
        entry = '/mnt/net01/boot_network.py'
        if entry in argv:
            ready_path = Path(os.environ['EXP02_HOST_READY']).resolve()
            repo = Path(__file__).resolve().parents[3]
            container_ready = '/mnt/' + ready_path.relative_to(repo).as_posix()
            offset = argv.index(entry)
            if argv[offset + 1:offset + 3] != ['--ready', container_ready]:
                raise RuntimeError('Controlled boot does not match the admitted EXP-02 case')
            ready = load(ready_path)
            for path, digest in ready['exp02']['source_bindings'].items():
                if hashlib.sha256((repo / path).read_bytes()).hexdigest() != digest:
                    raise RuntimeError(f'Bound EXP-02 source changed: {path}')
            shim = '/mnt/' + Path(__file__).resolve().parent.relative_to(repo).as_posix()
            suffix = '\nexec "$@"'
            script, = (i for i, argument in enumerate(argv) if argument.endswith(suffix))
            argv[script] = (argv[script][:-len(suffix)]
                + '\nexport EXP02_READY=' + shlex.quote(container_ready)
                + '\nexport PATH=' + shlex.quote(shim) + ':"$PATH"' + suffix)
    elif name == 'python3':
        binary = '/usr/bin/python3'
        if argv[:2] == ['-B', '/mnt/net01/exploration_controller_bootstrap.py']:
            ready, case = scoped_case()
            argv[1] = '/mnt/' + ready['coordination_variant']['hq_bootstrap']
            os.environ.update(EXP02_WORKORDER='/mnt/' + ready['exp02']['workorder'],
                              BASE26_SELECTION='plain', BASE26_MAP=ready['map'])
            with (case / 'exp02-hq-bootstrap.json').open('x') as stream:
                json.dump(dict(argv=argv, session=ready['network']['session_id'],
                               source_bindings=ready['exp02']['source_bindings']), stream, indent=2)
    elif name == 'ros2':
        binary = '/opt/ros/humble/bin/ros2'
        if argv[:3] == ['launch', '--noninteractive', '/mnt/net01/nav2_footprint_critic_launch.py']:
            ready, case = scoped_case()
            argv[2] = '/mnt/' + ready['coordination_variant']['localization_launcher']
            os.environ['NAVIGATION_STAGE_CONTINUOUS_SLAM_CASE'] = str(case)
    else:
        raise RuntimeError(f'Unexpected EXP-02 runtime shim name {name}')
    os.execv(binary, [binary, *argv])


def scoped_case():
    ready = load(Path(os.environ['EXP02_READY']))
    case = Path('/mnt') / ready['case_relative_phase']
    net = ready['network']
    if (str(case) != os.environ.get('BASE01_RUN_DIR')
            or str(net['session_id']) != os.environ.get('NET01_SESSION_ID')
            or os.environ.get('ROS_DOMAIN_ID') != '92'
            or os.environ.get('NET01_DIRECT_REFERENCE') != '1'
            or os.environ.get('NET01_NAVIGATION_SHARED_MAP_REVISION') != 'a0-shared-navigation-active-route-v3'
            or os.environ.get('NET01_NAVIGATION_SEED_ROUTE_REVISION') != 'a0-approved-shared-seed-route-v1'
            or not all(ready[key] is True for key in ('execution_authorized',
                        'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise RuntimeError('EXP-02 shim requires its own released A0 stage-v2 case')
    return ready, case


if __name__ == '__main__':
    main()
