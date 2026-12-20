#!/usr/bin/python3
"""Dispatch the admitted HQ and navigation processes for one sealed order."""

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
        central = False
        if argv[:2] == ['-B', '/mnt/net01/exploration_controller_bootstrap.py']:
            ready, case = scoped_case('hq')
            argv[1] = '/mnt/' + ready['coordination_variant']['hq_bootstrap']
            os.environ.update(EXP02_WORKORDER='/mnt/' + ready['exp02']['workorder'],
                              BASE26_SELECTION='plain', BASE26_MAP=ready['map'])
            evidence = dict(argv=argv, session=ready['network']['session_id'],
                            source_bindings=ready['exp02']['source_bindings'])
            if 'transport' in ready.get('tb_t98', {}):
                central = True
                evidence.update(transport=ready['tb_t98']['transport'], domain=int(os.environ['ROS_DOMAIN_ID']),
                                business_config=os.environ['EXP02_READY'])
            with (case / 'exp02-hq-bootstrap.json').open('x') as stream:
                json.dump(evidence, stream, indent=2)
        elif argv[:2] == ['-B', '/mnt/net01/bound_peer.py']:
            ready, case = scoped_case('peer')
            if 'transport' in ready.get('tb_t98', {}):
                central = True
                if (argv[argv.index('--session-id')+1] != os.environ['NET01_SESSION_ID']
                        or argv[argv.index('--execution-profile')+1] != os.environ['NET01_EXECUTION_PROFILE']
                        or argv[argv.index('--directory')+1] != str(case)):
                    raise RuntimeError('BoundPeer parameters differ from the released case')
                argv[argv.index('--scene') + 1] = os.environ['EXP02_READY']
                argv[1] = '/mnt/tools/tb_t98/transport_qos.py'
        elif argv[:2] == ['-B', '/mnt/net01/shared_navigation_map.py']:
            ready, case = scoped_case('merge')
            if 'transport' in ready.get('tb_t98', {}):
                central = True
                poses = [float(r[k]) for r in ready['robots'] for k in ('x', 'y', 'yaw')]
                if '--relay' in argv or [a for a in argv if a.startswith('map_poses:=')] != ['map_poses:='+str(poses)]:
                    raise RuntimeError('Expected central merge with the sealed calibration')
        if central:
            argv = ['-B', '/mnt/tools/tb_t98/endpoint.py', 'central', binary, *argv]
    elif name == 'ros2':
        binary = '/opt/ros/humble/bin/ros2'
        if argv[:3] == ['launch', '--noninteractive', '/mnt/net01/nav2_footprint_critic_launch.py']:
            ready, case = scoped_case('launch')
            argv[2] = '/mnt/' + ready['coordination_variant']['localization_launcher']
            os.environ['NAVIGATION_STAGE_CONTINUOUS_SLAM_CASE'] = str(case)
    else:
        raise RuntimeError(f'Unexpected EXP-02 runtime shim name {name}')
    os.execv(binary, [binary, *argv])


def scoped_case(role):
    path = Path(os.environ['EXP02_READY'])
    ready = load(path)
    case = Path(os.environ['BASE01_RUN_DIR'])
    net = ready['network']
    gateway = 'transport' in ready.get('tb_t98', {})
    # The launch parent checks the full order before passing only calibration
    # and business identifiers to every child, including Nav2 and SLAM.
    child = gateway and role in ('peer', 'merge')
    if not child and (case != Path('/mnt') / ready['case_relative_phase']
            or not all(ready[key] is True for key in ('execution_authorized',
                        'authorized_gz01_execution', 'authorized_net01_execution'))):
        raise RuntimeError('EXP-02 shim requires its own released case')
    domain, direct = '92', '1'
    if gateway:
        from tools.tb_t98.transport import LAUNCHER, ROBOT_DOMAINS, TRANSPORT, WALL_TRANSPORT_PROFILE_ID, validate_transport
        if (os.environ.get('NET01_MODE') != 'A' or os.environ.get('NET01_ROS_DELAY_WALL_MS') != '0'
                or os.environ.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID):
            raise RuntimeError('Unexpected v3 D0 process configuration')
        domain = '91' if role in ('hq', 'peer', 'merge') else '92'
        direct = '0'
        business = case.parent/'prepared'/f'{case.name}.business.json'
        if child:
            topology = dict(transport=TRANSPORT, robot_domains=ROBOT_DOMAINS)
            if 'motion_revision' in ready['tb_t98']:
                from tools.tb_t98.motion import REVISION, motion_period_ns
                motion_period_ns(ready['tb_t98'])
                topology.update(motion_revision=REVISION, decision_period_s=ready['tb_t98']['decision_period_s'])
            if 'hq_revision' in ready['tb_t98']:
                from tools.tb_t98.cadence import HQ_REVISION
                topology.update(hq_revision=HQ_REVISION)
            if 'static_tf' in ready['tb_t98']:
                from tools.tb_t98.cadence import STATIC_TF
                topology.update(static_tf=STATIC_TF)
            if path != business or ready['tb_t98'] != topology:
                raise RuntimeError('Expected only the released business configuration')
        else:
            validate_transport(ready)
            coord = ready['coordination_variant']
            if (coord['hq_bootstrap'] != 'tools/tb_compare/hq.py' or coord['localization_launcher'] != LAUNCHER
                    or Path('/mnt')/ready['tb_t98']['business_config'] != business):
                raise RuntimeError('Unexpected v3 D0 launch or business configuration')
            os.environ['EXP02_READY'] = str(business)
    if (str(net['session_id']) != os.environ.get('NET01_SESSION_ID')
            or os.environ.get('ROS_DOMAIN_ID') != domain
            or os.environ.get('NET01_DIRECT_REFERENCE') != direct
            or os.environ.get('NET01_NAVIGATION_SHARED_MAP_REVISION') != 'a0-shared-navigation-active-route-v3'
            or os.environ.get('NET01_NAVIGATION_SEED_ROUTE_REVISION') != 'a0-approved-shared-seed-route-v1'):
        raise RuntimeError(f'EXP-02 shim requires its own released case and domain for {role}')
    return ready, case


if __name__ == '__main__':
    main()
