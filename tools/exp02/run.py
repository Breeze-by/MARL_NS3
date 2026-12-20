#!/usr/bin/env python3
"""Seal and execute individual cases through the controlled ROS host."""

import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from xml.etree import ElementTree


REPO = Path(__file__).resolve().parents[2]
CODE = Path(__file__).resolve().parent
TEMPLATE = REPO / 'local-runs/base26-v2/ready/h02.json'
sys.path.insert(0, str(REPO / 'local-runs/q418'))
import post_case
import run_batch


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False)
        stream.write('\n')


def utc():
    return datetime.now(timezone.utc).isoformat()


def relative(path):
    return path.relative_to(REPO).as_posix()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def file_bindings(paths):
    return {relative(path): digest(path) for path in paths}


def first_observer_record(path):
    if not path.exists():
        return None
    with path.open() as stream:
        line = stream.readline()
    if not line.endswith('\n'):
        return None
    return json.loads(line)


def observer_ready(path):
    row = first_observer_record(path)
    return row is not None and row['kind'] == 'observer_ready' and row['ros_domain_id'] == 92


def make_shims(task):
    directory = task / 'shim'
    directory.mkdir(exist_ok=True)
    source = CODE / 'runtime_shim.py'
    shims = []
    for name in ('bwrap', 'python3', 'ros2'):
        target = directory / name
        if not target.exists():
            shutil.copyfile(source, target)
            target.chmod(0o755)
        elif target.read_bytes() != source.read_bytes():
            raise RuntimeError(f'Existing task shim differs from current source: {target}')
        shims.append(target)
    return shims


def stop_observer(process, path):
    if process.poll() is not None:
        return
    row = first_observer_record(path)
    child = None if row is None else row.get('pid')
    try:
        # Keep the bwrap parent alive until its child flushes the last witness.
        owned_child = isinstance(child, int) and child > 1 and os.getpgid(child) == process.pid
    except ProcessLookupError:
        owned_child = False
    try:
        if owned_child:
            os.kill(child, signal.SIGINT)
        else:
            os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        process.wait(timeout=5)


def prepare(args, task):
    for name in ('i', 'scenes', 'workorders', 'prepared', 'ready', 'observe', 'driver-logs', 'post-exit'):
        (task / name).mkdir(parents=True, exist_ok=True)
    identity = args.identity
    scene = post_case.read(args.scene)
    workorder = post_case.read(args.workorder)
    if args.physics_seed is not None:
        scene['physics_seed'] = args.physics_seed
    world = REPO / scene['world_relative_phase']
    world.relative_to(REPO)
    scene['world_sha256'] = digest(world)
    scene['maximum_autonomy_sim_s'] = 120
    scene['maximum_decisions'] = 23
    scene_path = task / 'scenes' / f'{identity}.json'
    order_path = task / 'workorders' / f'{identity}.json'
    workorder['physical_case_id'] = identity
    workorder['window_g'] = [20, 140]
    if any(not 0 <= g['release_g'] <= 135 for g in workorder.get('goals', [])):
        raise ValueError('Fixed goal release must precede or equal the final G135 decision slot')
    if workorder.get('mode') not in (None, 'fixed', 'exploration'):
        raise ValueError('Unknown task mode')
    if workorder.get('mode') != 'exploration' and not workorder.get('goals'):
        raise ValueError('Fixed task has no scheduled targets')
    if workorder.get('injections') or workorder.get('c0_feasibility', {}).get('eligible_for_a0') is False:
        raise ValueError('This static or injected workorder has no fixed-task A0 execution admission')
    hq = CODE / 'fixed_goal_bootstrap.py'
    source_paths = [TEMPLATE, world, CODE / 'run.py', CODE / 'fixed_goal_bootstrap.py',
                    CODE / 'observe.py', *make_shims(task)]
    if any('endpoint_tolerance' in goal or 'endpoint_zone' in goal
           for goal in workorder.get('goals', [])):
        from region_goal_bootstrap import load_regions
        load_regions(workorder)
        hq = CODE / 'region_goal_bootstrap.py'
        source_paths.append(hq)
    native_output = native_world = None
    backend = getattr(args, 'native_contact_backend', None)
    if args.native_contacts:
        native_output = relative(task / 'observe' / f'{identity}.native.jsonl')
        native_world = ElementTree.parse(world).getroot().find('world').attrib['name']
        recorder = '.exp02-native-contacts'
        if backend:
            from tools.tb_t98.native_contacts import BACKEND, LIBRARY
            if backend != BACKEND:
                raise ValueError('Unregistered contact observer')
            recorder = LIBRARY
        source_paths += [CODE / 'native_contacts.py', CODE / 'native_contacts.cc',
                         task / 'observe' / recorder]
    bindings = file_bindings(source_paths)
    save(scene_path, scene)
    save(order_path, workorder)
    bindings.update(file_bindings([scene_path, order_path]))
    seeds = dict(physics_seed=scene['physics_seed'], network_seed=args.native_seed, native_rng_run=1)
    case = relative(task / identity)
    socket = relative(task / 'i' / f'{identity}.sock')
    ram = f'/dev/shm/{task.name}-{identity}'
    plan_path = task / 'prepared' / f'{identity}.json'
    ready_path = task / 'ready' / f'{identity}.json'
    output = task / 'post-exit' / identity
    ready = post_case.read(TEMPLATE)
    ready.update(status='EXP02_PREPARED', execution_authorized=False,
        authorized_gz01_execution=False, authorized_net01_execution=False,
        protocol_relative_phase=relative(plan_path), case_relative_phase=case,
        scene_relative_phase=relative(scene_path), scene_sha256=bindings[relative(scene_path)],
        world_sha256=scene['world_sha256'], fixed_seeds=seeds, map=scene['id'],
        physical_case_id=identity, logical_slot=identity, trial_slot=args.session,
        cohort='EXP02', comparison_group='EXP02-ROS-A0',
        common_start_xy_yaw=[[robot[key] for key in ('x', 'y', 'yaw')] for robot in scene['robots']],
        ready_generated_utc=utc(),
        purpose='EXP-02 path conflict, loss of progress and physical evidence',
        formal_checkpoint={'scope': 'Single-use EXP-02 preregistered diagnostic physical attempt'},
        root_review=None)
    area = scene.get('reference_area_m2')
    if area is not None:
        ready['reference'] = dict(cells=round(area / .0025), area_m2=area)
    ready['evaluation'] = dict(entry='tools/exp02/analyze.py', primary='EXP-02 navigation diagnostics',
                               truth_only_offline=True, task_window_g=[20, 140])
    ready['network'].update(label=f'{task.name}-{identity}-A0', session_id=args.session,
        native_rng_seed=seeds['network_seed'], native_rng_run=1, socket_relative_repo=socket,
        socket_container='/mnt/' + socket, hub_output_relative_repo=case + '.network', native_evidence_ram=ram)
    ready['coordination_variant'].update(hq_bootstrap=relative(hq),
        localization_launcher='net01/navigation_stage/continuous_slam_launch.py')
    ready['coordination_variant']['source_sha256'].update(bindings)
    ready['exp02'] = dict(workorder=relative(order_path), source_bindings=bindings,
        repository_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip(),
        observer=relative(task / 'observe' / f'{identity}.jsonl'),
        native_contacts=native_output, native_world=native_world,
        baseline_template=relative(TEMPLATE),
        phase='fixed_goal_diagnostic' if workorder.get('mode') != 'exploration' else 'frozen_exploration')
    if backend:
        ready['exp02']['native_contact_backend'] = backend
    slot = dict(id=identity, session_id=args.session, case_relative_repo=case, physical_path='A0',
        scene_relative_repo=relative(scene_path), ready_relative_repo=relative(ready_path),
        socket_relative_repo=socket, network_relative_repo=case + '.network', native_evidence_ram=ram,
        native_rng_seed=args.native_seed, native_rng_run=1, expected_ros_delay=ready['network']['ros_delay'],
        hold_applicable=False, post_exit_proof_relative_repo=relative(output / 'proof.json'))
    plan = dict(created_utc=utc(), slot=slot, ready=ready)
    save(plan_path, plan)
    print(json.dumps(dict(prepared=relative(plan_path), **slot)), flush=True)


def execute(args, task):
    identity = args.identity
    plan = post_case.read(task / 'prepared' / f'{identity}.json')
    ready, slot = plan['ready'], plan['slot']
    ready_path = REPO / slot['ready_relative_repo']
    journal = task / 'execution.jsonl'
    with (task / 'execution.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if any(digest(REPO / name) != expected for name, expected in ready['exp02']['source_bindings'].items()):
            raise RuntimeError('A sealed EXP-02 input changed')
        isolated = 'transport' in ready.get('tb_t98', {})
        if isolated:
            sys.path.insert(0, str(REPO))
            from tools.tb_t98.transport import validate_transport
            validate_transport(ready)
            if (slot['physical_path'] != ready['network']['comparison_condition']
                    or slot['expected_ros_delay'] != ready['network']['ros_delay']
                    or slot['hold_applicable'] is not True):
                raise ValueError('Prepared slot differs from the D0 gateway contract')
        post_case.preflight(plan, slot, ready, REPO)
        transport = ready['network']['ros_delay']['condition']
        ready.update(status='ROOT_RELEASED_EXP02', execution_authorized=True,
                     authorized_gz01_execution=True, authorized_net01_execution=True,
                     root_review=dict(scope=f'User authorized single ROS-{transport} work order {identity}',
                                      issued_utc=utc()))
        save(ready_path, ready)
        snapshot = task / 'source-snapshots' / identity
        snapshot.mkdir(parents=True)
        for name in ready['exp02']['source_bindings']:
            source = REPO / name
            if source.parent == CODE:
                shutil.copy2(source, snapshot / source.name)
        observer = REPO / ready['exp02']['observer']
        observer_cmd = ['bash', 'net01/ros-python.sh', '/mnt/tools/exp02/observe.py',
                        '--output', '/mnt/' + relative(observer)]
        host_cmd = [sys.executable, '-B', 'net01e/followup01/production_host.py', '--ready', str(ready_path)]
        env = dict(os.environ, EXP02_HOST_READY=str(ready_path), PATH=f'{task / "shim"}:{os.environ["PATH"]}')
        native_path = ready['exp02'].get('native_contacts')
        commands = [observer_cmd]
        # The world plugin is owned and closed by gzserver. No second writer.
        external = native_path and not ready['exp02'].get('native_contact_backend')
        if external:
            native_cmd = ['bash', 'net01/ros-python.sh', '/mnt/tools/exp02/native_contacts.py',
                          '--output', '/mnt/' + native_path, '--world', ready['exp02']['native_world'],
                          '--prebuilt-only']
            commands.append(native_cmd)
        commands.append(host_cmd)
        run_batch.append(journal, identity, 'ADMITTED', ready=relative(ready_path), commands=commands)
        native = None
        with ExitStack() as stack:
            if isolated:
                keys = stack.enter_context(TemporaryDirectory(dir=task, prefix='.dds-'))
                subprocess.run(['bash', 'net01/ros-python.sh', '/mnt/tools/tb_t98/secure_dds.py',
                                '/mnt/' + relative(Path(keys))], cwd=REPO, check=True)
                env['TB_SECURITY_ROOT'] = keys
            obs_log = stack.enter_context((task / 'driver-logs' / f'{identity}.observe.log').open('x'))
            host_log = stack.enter_context((task / 'driver-logs' / f'{identity}.host.log').open('x'))
            monitor = subprocess.Popen(observer_cmd, cwd=REPO, env=env if isolated else None,
                                       stdout=obs_log, stderr=subprocess.STDOUT,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
            stack.callback(stop_observer, monitor, observer)
            deadline = time.monotonic() + 15
            while not observer_ready(observer) and monitor.poll() is None and time.monotonic() < deadline:
                time.sleep(.1)
            if monitor.poll() is not None or not observer_ready(observer):
                raise RuntimeError('Independent observer failed before host dispatch')
            if external:
                native_log = stack.enter_context((task / 'driver-logs' / f'{identity}.native-contacts.log').open('x'))
                native = subprocess.Popen(native_cmd, cwd=REPO, stdout=native_log, stderr=subprocess.STDOUT,
                                          stdin=subprocess.DEVNULL, start_new_session=True)
                stack.callback(stop_observer, native, REPO / native_path)
            with subprocess.Popen(host_cmd, cwd=REPO, env=env, stdout=host_log,
                                  stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL) as host:
                run_batch.append(journal, identity, 'HOST_STARTED', pid=host.pid, observer_pid=monitor.pid,
                                 native_observer_pid=None if native is None else native.pid)
                print(f'{identity}: ROS-{transport} host PID {host.pid}', flush=True)
                status = host.wait()
        run_batch.append(journal, identity, 'HOST_EXITED', returncode=status,
                         observer_returncode=monitor.returncode,
                         native_observer_returncode=None if native is None else native.returncode)
        output = REPO / slot['post_exit_proof_relative_repo']
        output.parent.mkdir()
        try:
            proof = post_case.verify(plan, slot, ready, output, REPO)
            run_batch.verify_post_exit(proof, slot)
        except (OSError, KeyError, RuntimeError, ValueError) as error:
            run_batch.append(journal, identity, 'UNQUALIFIED_PRESERVED', error=repr(error))
            print(f'{identity}: no complete original closure proof: {error}', flush=True)
            return 2
        ram = Path(slot['native_evidence_ram'])
        if ram.is_symlink() or ram != Path('/dev/shm') / f'{task.name}-{identity}':
            raise RuntimeError('Unexpected temporary native evidence path')
        if ram.exists():
            shutil.rmtree(ram)
        save(output.parent / 'RAM-release.json', dict(source=str(ram), disk_raw_retained=True, utc=utc()))
        qualified = (status == 0 and proof['original_run_stop_network_qualification'] is True
                     and all(value is True for value in proof['engineering_checks'].values()))
        run_batch.append(journal, identity, 'QUALIFIED_WINDOW' if qualified else 'STOPPED_WITH_CLOSURE',
                         proof=relative(output), host_returncode=status)
        print(f'{identity}: {"qualified" if qualified else "stopped with closure"}', flush=True)
        return 0 if qualified else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', default='e02')
    actions = parser.add_subparsers(dest='action', required=True)
    prep = actions.add_parser('prepare')
    prep.add_argument('identity')
    prep.add_argument('--scene', type=Path, required=True)
    prep.add_argument('--workorder', type=Path, required=True)
    prep.add_argument('--session', type=int, required=True)
    prep.add_argument('--native-seed', type=int, required=True)
    prep.add_argument('--physics-seed', type=int)
    prep.add_argument('--native-contacts', action='store_true')
    actions.add_parser('run').add_argument('identity')
    args = parser.parse_args()
    if not all(re.fullmatch('[a-z][a-z0-9-]{1,15}', value) for value in (args.task, args.identity)):
        parser.error('Use short task-owned IDs for the native Unix socket path')
    task = REPO / 'local-runs' / args.task
    return prepare(args, task) if args.action == 'prepare' else execute(args, task)


if __name__ == '__main__':
    sys.exit(main())
