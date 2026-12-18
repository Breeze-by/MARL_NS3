"""Activate extra FollowPath safety owners in a sealed ROS-direct pilot."""

import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace


REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve()
BOOT = REPO / 'net01/boot_network.py'
RUNNER = REPO / 'net01/run_network_case.py'
GATEWAY = REPO / 'net01e/followup01/production_gateway.py'
ROBOTS = ('tb1', 'tb2', 'tb3')
VERSION = 'exp03-follow-path-runtime-v1'


def admission(original):
    path = Path(os.environ['EXP02_READY']).resolve()
    ready = json.loads(path.read_text())
    net = ready['network']
    case = REPO / ready['case_relative_phase']
    selected = ready['exp03_follow_path']
    if (selected != dict(version=VERSION, entry=HERE.relative_to(REPO).as_posix())
            or net['direct_reference'] is not True or net['mode'] != 'A'
            or net['ros_delay']['condition'] != 'A0' or os.environ['ROS_DOMAIN_ID'] != '92'
            or not all(ready[key] is True for key in ('execution_authorized',
                        'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise ValueError('FollowPath requires an explicitly released, bound A0 case')
    if original in (BOOT, RUNNER) and Path(sys.argv[sys.argv.index('--ready') + 1]).resolve() != path:
        raise ValueError('FollowPath wrapper READY differs from the original entry argument')
    if original != BOOT and (os.environ['NET01_SESSION_ID'] != str(net['session_id'])
                              or Path(os.environ['GZ01_CASE']) != case):
        raise ValueError('FollowPath process is outside its admitted case or session')
    if original == GATEWAY and (sys.argv[sys.argv.index('--session-id') + 1] != str(net['session_id'])
                                or Path(sys.argv[sys.argv.index('--directory') + 1]) != case):
        raise ValueError('FollowPath gateway command identity differs from the admitted case')
    return case, net['session_id']


def add_pilot_topics(command):
    for robot in ROBOTS:
        for name in ('follow_path/_action/status', 'follow_path/_action/feedback',
                     'shared_navigation/map', 'shared_navigation/link_map'):
            topic = f'/{robot}/{name}'
            if topic not in command:
                command.append(topic)


def subprocess_for(child, *, bag=False):
    def popen(command, *args, **kwargs):
        command = list(command)
        if command[:3] == [sys.executable, '-B', str(child)]:
            command.insert(2, str(HERE))
        elif bag and command[:3] == ['ros2', 'bag', 'record']:
            add_pilot_topics(command)
        return subprocess.Popen(command, *args, **kwargs)

    return SimpleNamespace(Popen=popen, run=subprocess.run, STDOUT=subprocess.STDOUT,
                           TimeoutExpired=subprocess.TimeoutExpired)


def main():
    original = Path(sys.argv.pop(1))
    if original not in (BOOT, RUNNER, GATEWAY):
        raise ValueError('Unexpected original entry for the FollowPath wrapper')
    sys.argv[0] = str(original)
    case, session = admission(original)
    sys.path[:0] = [str(original.parent), str(REPO), str(REPO / 'net01')]
    if original == BOOT:
        import boot_network
        boot_network.subprocess = subprocess_for(RUNNER)
        engine = boot_network
    elif original == RUNNER:
        import run_network_case
        from tools.exp03 import follow_path_supervisor
        follow_path_supervisor.install(run_network_case)
        run_network_case.subprocess = subprocess_for(GATEWAY, bag=True)
        engine = run_network_case
    else:
        import production_gateway
        from tools.exp03 import follow_path_guard
        follow_path_guard.install_gateway()
        engine = production_gateway
    # The original boot owns creation of the physical-case directory.
    witness = case.with_name(f'{case.name}.follow-path-{original.stem}.json')
    with witness.open('x') as stream:
        json.dump(dict(version=VERSION, original=str(original), session_id=session, pid=os.getpid()), stream)
    return engine.main()


if __name__ == '__main__':
    raise SystemExit(main())
