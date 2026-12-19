"""Waffle F1+A2+C0, isolated gateway and three robot domains, central T98 stop."""
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from unittest.mock import patch

from . import batch
from .batch import REPO, base, read, run
from .transport import DELAY, LAUNCHER, ROBOT_DOMAINS, TRANSPORT, validate_transport

BASELINE = 'waffle-f1-a2-c0-v1'
STOP = 't98-spin-exit-v1'
CLOCK = REPO/'net01/time_controller.py'
TEMPLATE = REPO/'inputs/navigation-stage-v3/template.json'
SLAM = REPO/'workspace/src/slam_toolbox'
SLAM_BUILD = '/project/workspace/build/slam_toolbox'
SLAM_BINARIES = ('libmultirobot_slam_toolbox.so', 'multirobot_slam_toolbox_node')
# These three files implement only the dispatch-stop handshake. No reservation
# coordinator, solver, relay or previous task is installed.
FIX = REPO/'tools/exp08'
SOURCES = [Path(__file__).resolve(), CLOCK, FIX/'t98_stop.patch',
           FIX/'time_stop.patch', FIX/'stop_barrier.py',
           batch.CODE/'transport.py', batch.CODE/'gateway_audit.py', batch.CODE/'relay.py',
           batch.CODE/'ports.py', batch.CODE/'protocol.py', batch.CODE/'endpoint.py',
           batch.CODE/'secure_dds.py', batch.CODE/'transport_qos.py',
           REPO/'tools/analyze_consumer_trace.py',
           REPO/LAUNCHER, REPO/'net01/navigation_stage/four_transport_slam_launch.py',
           REPO/'net01/navigation_stage/four_transport_contract.py',
           SLAM/'include/slam_toolbox/slam_toolbox_multirobot.hpp',
           SLAM/'src/slam_toolbox_multirobot.cpp', SLAM/'src/slam_toolbox_multirobot_node.cpp']
original_schedule = batch.schedule
original_overlay = batch.runner_overlay
original_execute = batch.execute
original_plan = batch.plan


def schedule(name, cases):
    manifest = original_schedule(name, cases)
    if any(not s['identity'].endswith('f1a2') for s in manifest['slots']):
        raise ValueError('The Waffle baseline requires a map, number 1–99 and f1a2')
    return dict(manifest, baseline=BASELINE, stop_revision=STOP, transport=TRANSPORT,
                robot_domains=ROBOT_DOMAINS)


def build_slam(task):
    """Rebuild both users of the multi-robot class layout without writing to BASE."""
    base_dir = REPO.parents[1]/'base-01-econ'
    with TemporaryDirectory(dir=task) as tmp:
        build = Path(tmp)/'slam_toolbox'
        shutil.copytree(base_dir/'workspace/build/slam_toolbox', build, symlinks=True)
        subprocess.run([
            '/usr/bin/bwrap', '--unshare-user', '--uid', '0', '--gid', '0', '--die-with-parent',
            '--ro-bind', base_dir/'isolation/rootfs', '/', '--tmpfs', '/tmp', '--dev', '/dev',
            '--ro-bind', '/proc', '/proc', '--ro-bind', base_dir, '/project',
            '--ro-bind', SLAM, '/project/workspace/src/slam_toolbox',
            '--bind', build, SLAM_BUILD, '--chdir', SLAM_BUILD,
            '/usr/bin/env', '-i', 'PATH=/usr/bin:/bin', 'HOME=/tmp', 'LANG=C.UTF-8',
            'make', '-B', '-j1', 'multirobot_slam_toolbox/fast', 'multirobot_slam_toolbox_node/fast',
        ], check=True)
        (task/'slam').mkdir()
        for binary in SLAM_BINARIES:
            (build/binary).rename(task/'slam'/binary)


def task_sources(task):
    return [task/'time_controller.py', task/'passwd', *(task/'slam'/binary for binary in SLAM_BINARIES)]


def overlay(task):
    runner, shims = original_overlay(task)
    build_slam(task)
    # Only the isolated boot namespace runs as UID 1000. Keep BASE unchanged.
    users = (REPO.parents[1]/'base-01-econ/isolation/rootfs/etc/passwd').read_text()
    if not any(row.split(':')[2] == '1000' for row in users.splitlines() if row):
        users = users.rstrip('\n') + '\nwaffle:x:1000:1000:Waffle ROS runtime:/root:/usr/sbin/nologin\n'
    (task/'passwd').write_text(users)
    (task/'passwd').chmod(0o444)
    controller = task/'time_controller.py'
    for change, args in [('t98_stop.patch', [runner]), ('time_stop.patch', ['-o',controller,CLOCK])]:
        with (FIX/change).open('rb') as stream:
            subprocess.run(['patch','--batch','--fuzz=0','--no-backup-if-mismatch',*args],
                           stdin=stream, cwd=REPO, check=True)
    runner.chmod(0o444)
    controller.chmod(0o444)

    # This controller starts before the GZ01 boot process. Mount the change
    # only in its namespace, leaving the original adapter checks in force.
    shim = task/'shim/bwrap'
    text = shim.read_text()
    site = "        if entry in argv:"
    if text.count(site) != 1:
        raise ValueError('Unexpected boot shim')
    mount = """        repo = Path(__file__).resolve().parents[3]
        sys.path.insert(0, str(repo))
        from tools.tb_t98.secure_dds import security_env
        pos = argv.index('--chdir')
        argv[pos:pos] = ['--ro-bind', os.environ['TB_SECURITY_ROOT'], '/tmp/tb-security']
        index, = (i for i, part in enumerate(argv) if part.startswith('ROS_DOMAIN_ID='))
        settings = security_env(Path('/tmp/tb-security'), argv[index].split('=',1)[1])
        argv[index:index+1] = [key+'='+value for key, value in settings.items()]
        sidecar = '/mnt/net01/time_controller.py'
        if sidecar in argv:
            ready = load(Path(os.environ['EXP02_HOST_READY']))
            directory = '/mnt/' + ready['case_relative_phase'] + '.time-control'
            net = ready['network']
            if argv[argv.index(sidecar)+1:] != ['--ack-socket', directory+'/ack.sock',
                    '--output', directory+'/coordinator.json', '--session-id', str(net['session_id']),
                    '--execution-profile', net['execution_profile']]:
                raise RuntimeError('Unexpected baseline time controller')
            source = Path(__file__).resolve().parents[1]/'time_controller.py'
            key = source.relative_to(source.parents[2]).as_posix()
            if hashlib.sha256(source.read_bytes()).hexdigest() != ready['exp02']['source_bindings'][key]:
                raise RuntimeError('Changed baseline time controller')
            pos = argv.index('--chdir')
            argv[pos:pos] = ['--ro-bind', str(source), sidecar]
"""
    # BASE install symlinks resolve to the build directory in the boot namespace.
    slam = f"""
            if '--unshare-user' in argv:
                argv[argv.index('--uid')+1] = '1000'
                argv[argv.index('--gid')+1] = '1000'
                proc = argv.index('/proc')-1
                if argv[proc:proc+3] != ['--ro-bind', '/proc', '/proc']:
                    raise RuntimeError('Unexpected boot proc mount')
                argv[proc:proc+3] = ['--proc', '/proc']
            pos = argv.index('--chdir')
            passwd = Path(__file__).resolve().parents[1]/'passwd'
            argv[pos:pos] = ['--ro-bind', str(passwd), '/etc/passwd']
            for artifact in {SLAM_BINARIES!r}:
                source = Path(__file__).resolve().parents[1]/'slam'/artifact
                argv[pos:pos] = ['--ro-bind', str(source), '{SLAM_BUILD}/'+artifact]"""
    shim.write_text(text.replace(site, mount+site+slam))
    return runner, shims


def seal_gateway(task, order, save):
    """Apply D0 after the T98 runner has sealed its own inputs."""
    ready, slot = order['ready'], order['slot']
    name = slot['id']
    backend = 'D0 gateway, separate full-CDR links per robot, ROS domains 93/94/95'
    ready.update(comparison_group='Waffle-v3-D0', communication_arm='A1', physical_path='A1',
                 experiment_condition='A1', startup_delivery_path=backend)
    ready['network'].update(label=f'{task.name}-{name}-D0', direct_reference=False,
                            comparison_condition='A1', ros_delay=DELAY, business_backend=backend)
    ready['actual_parameters'].update(comparison_condition='A1', experiment_condition='A1',
        nominal_added_one_way_delay_wall_ms=0, proxy_ActionWire_reliable=False)
    ready['purpose'] = ready['formal_checkpoint']['scope'] = (
        'Waffle F1+A2+C0, C91, simulation 92, robots 93/94/95, central T98 stop')
    ready['behavior_contract']['baseline'] = 'F1+A2+C0, D0 gateway, original motion and stop protections'
    for section in ('actual_parameters', 'behavior_contract'):
        ready[section]['navigation_progress']['scope'] = (
            'Cross-recovery translation progress from source-stamped odometry received at C91 via D0')
    ram = ready['ram_storage_contract']
    ram['host_wiring'] = ram['host_wiring'].replace('Original q literalA0', 'D0')
    ready['coordination_variant']['localization_launcher'] = LAUNCHER
    slot.update(physical_path='A1', expected_ros_delay=DELAY, hold_applicable=True)

    # Only calibration and policy identifiers cross into the business processes.
    path = task/'prepared'/f'{name}.business.json'
    config = ready['exp05_maps']
    robots = [{k: robot[k] for k in ('name','x','y','yaw')}
              for robot in read(REPO/ready['scene_relative_phase'])['robots']]
    network = dict(session_id=slot['session_id'])
    topology = dict(transport=TRANSPORT, robot_domains=ROBOT_DOMAINS)
    save(path, dict(
        robots=robots,
        exp05_maps={k: config[k] for k in ('reference','frontier_variant','assignment_variant',
                                         'coordination_variant','map','scene_id')},
        network=network, exp02=dict(phase=ready['exp02']['phase']), tb_t98=topology))
    ready['tb_t98'].update(topology, business_config=run.relative(path))
    configs = [path]
    for robot in robots:
        label = robot['name']
        local = task/'prepared'/f'{name}.{label}.json'
        save(local, dict(robot=robot, network=network,
                         tb_t98=dict(transport=TRANSPORT, domain=ROBOT_DOMAINS[label])))
        configs.append(local)
    binding = run.file_bindings(configs)
    ready['exp02']['source_bindings'].update(binding)
    ready['coordination_variant']['source_sha256'].update(binding)
    validate_transport(ready)


def plan(task, manifest):
    # orders.prepare binds and snapshots these files alongside the original
    # sources, after runner_overlay has created the task-local controller.
    sources, save = batch.sources, run.save

    def bound(config):
        return sources(config) + SOURCES + task_sources(task)

    def seal(path, value):
        if path.parent == task/'workorders':
            value['scope'] = 'TurtleBot3 Waffle D0 gateway exploration, original C0 and navigation safety'
        elif path.parent == task/'prepared':
            seal_gateway(task, value, save)
        save(path, value)

    with (patch.multiple(run, TEMPLATE=TEMPLATE, save=seal),
          patch.multiple(batch, runner_overlay=overlay, sources=bound)):
        original_plan(task, manifest)


def validate_order(task, slot, ready):
    validate_transport(ready)
    name = slot['identity']
    config = batch.condition(name)
    coord = ready['coordination_variant']
    bindings = ready['exp02']['source_bindings']
    business = task/'prepared'/f'{name}.business.json'
    required = [TEMPLATE, *SOURCES, *task_sources(task), task/'t98-runner.py', business,
                *(task/'prepared'/f'{name}.{robot}.json' for robot in ROBOT_DOMAINS),
                task/'shim/bwrap', task/'shim/python3', task/'shim/ros2']
    if ready['exp02']['baseline_template'] != run.relative(TEMPLATE):
        raise ValueError('Wrong baseline template')
    if (not name.endswith('f1a2') or not config.items() <= ready['exp05_maps'].items()
            or ready['fixed_seeds']['physics_seed'] != slot['physics_seed']
            or ready['network']['session_id'] != slot['session']
            or ready['tb_t98']['business_config'] != run.relative(business)
            or coord['hq_bootstrap'] != 'tools/tb_compare/hq.py'
            or coord['localization_launcher'] != LAUNCHER
            or ready['tb_t98']['runner'] != run.relative(task/'t98-runner.py')
            or any(run.relative(p) not in bindings or
                   bindings[run.relative(p)] != coord['source_sha256'][run.relative(p)] for p in required)):
        raise ValueError(f'{name}: order does not match the F1+A2+C0 baseline')


def stop_evidence(task, slot, reason, window):
    name = slot['identity']
    final = read(task/(name+'.time-control')/'coordinator.json')['final']
    if final.get('exp08_stop_revision') != STOP or final['session_id'] != slot['session']:
        raise ValueError('Missing baseline time controller witness')
    barrier = final['attempt_entry_barrier']
    retired = barrier.get('retired')
    if reason == 't98_reached':
        request = read(task/name/'t98-stop-request.json')
        if (request['session_id'] != slot['session'] or request['bound_ns'] != round(window['end'] * 1e9)
                or (retired is not None and (not request.items() <= retired.items()
                                             or retired['slot_ns'] != barrier['next_slot_ns']))):
            raise ValueError('Inconsistent T98 stop request')
    elif retired is not None:
        raise ValueError('No barrier retirement on a budget stop')
    return dict(baseline=BASELINE, stop_revision=STOP, transport=TRANSPORT, retired=retired)


def execute(task, slot):
    validate_order(task, slot, read(task/'prepared'/f"{slot['identity']}.json")['ready'])
    record = base.record

    def witnessed(task, slot, state, **fields):
        if state == 'AUDITED':
            fields.update(stop_evidence(task, slot, fields['end_reason'], fields['actual_window']))
        return record(task, slot, state, **fields)

    with patch.object(base, 'record', witnessed):
        original_execute(task, slot)


def main():
    with patch.multiple(batch, schedule=schedule, plan=plan, execute=execute):
        batch.main()


if __name__ == '__main__':
    main()
