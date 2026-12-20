"""Waffle F1+A2+C0, isolated gateway and three robot domains, central T98 stop."""
from pathlib import Path
import shutil
import subprocess
from unittest.mock import patch

from . import batch, motion_build
from .cadence import HQ_REVISION, MOTION, STATIC_TF, contract, schedule_ns
from .native_contacts import BACKEND, CALIBRATION, LIBRARY, STOP_LIBRARY
from .batch import REPO, base, read, run
from .transport import DELAY, LAUNCHER, ROBOT_DOMAINS, TRANSPORT, validate_transport

BASELINE = 'waffle-f1-a2-c0-safe-v2.3'
STOP = 't98-spin-exit-v1'
CLOCK = REPO/'net01/time_controller.py'
TEMPLATE = REPO/'inputs/navigation-stage-v3/template.json'
SLAM = REPO/'workspace/src/slam_toolbox'
# These three files implement only the dispatch-stop handshake. No reservation
# coordinator, solver, relay or previous task is installed.
FIX = REPO/'tools/exp08'
SOURCES = [*motion_build.SOURCES, batch.CODE/'cadence.py', batch.CODE/'safe_stop.patch',
           batch.CODE/'native_contacts.py', batch.CODE/'factory_query.py', batch.CODE/'display_boot.py',
           batch.CODE/'server_stop.cc',
           *(CALIBRATION/name for name in ('contract.json','cleanup.json','summary.json')),
           batch.CODE/'hq_safety.py', batch.CODE/'motion.py', batch.CODE/'map_identity.py',
           Path(__file__).resolve(), CLOCK, FIX/'t98_stop.patch',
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


def schedule(name, cases, period_s=5):
    manifest = original_schedule(name, cases)
    if any(not s['identity'].endswith('f1a2') for s in manifest['slots']):
        raise ValueError('The Waffle baseline requires a map, number 1–99 and f1a2')
    contract(read(TEMPLATE)['startup_contract'], period_s)
    for slot in manifest['slots']:
        slot.update(decision_period_s=period_s, motion_revision=MOTION, hq_revision=HQ_REVISION, static_tf=STATIC_TF,
                    native_contact_backend=BACKEND)
    return dict(manifest, baseline=BASELINE, decision_period_s=period_s, motion_revision=MOTION,
                hq_revision=HQ_REVISION, static_tf=STATIC_TF, native_contact_backend=BACKEND,
                stop_revision=STOP, transport=TRANSPORT,
                robot_domains=ROBOT_DOMAINS)


def task_sources(task):
    return [task/'time_controller.py', task/'passwd', task/'shim/gz', task/'observe'/STOP_LIBRARY,
            *(task/key for key in motion_build.BINDINGS)]


def overlay(task, period_s):
    runner, shims = original_overlay(task)
    query = task/'shim/gz'
    shutil.copyfile(batch.CODE/'factory_query.py', query)
    query.chmod(0o755)
    motion_build.build(task)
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
    with (batch.CODE/'safe_stop.patch').open('rb') as changes:
        subprocess.run(['patch','--batch','--fuzz=0','--no-backup-if-mismatch',runner],
                       stdin=changes, cwd=REPO, check=True)
    anchor = "        self.execution_profile=load_profile(execution_profile)"
    clock = controller.read_text()
    if clock.count(anchor) != 1:
        raise ValueError('Unknown physical clock profile loader')
    controller.write_text(clock.replace(anchor, anchor + f'''
        from tools.tb_t98.cadence import contract
        self.execution_profile['startup_contract'] = contract(self.execution_profile['startup_contract'], {period_s})'''))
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
            argv.insert(argv.index(entry), '/mnt/tools/tb_t98/display_boot.py')
            argv[pos:pos] = ['--ro-bind', str(passwd), '/etc/passwd']
            for artifact, target in {motion_build.BINDINGS!r}.items():
                source = Path(__file__).resolve().parents[1]/artifact
                argv[pos:pos] = ['--ro-bind', str(source), target]"""
    shim.write_text(text.replace(site, mount+site+slam))
    return runner, shims


def seal_gateway(task, order, save, period_s):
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
    ready['behavior_contract']['baseline'] = 'F1+A2+C0, D0 gateway, local motion gate and latched stop'
    # The inherited transport profile remains independently bound at boot.
    # These are the effective HQ, clock barrier and supervisor settings.
    effective = contract(ready['startup_contract'], period_s)
    ready['tb_t98']['startup_contract'] = effective
    ready['actual_parameters'].update(startup_contract=effective['id'], decision_period_s=period_s,
                                      motion_revision=MOTION)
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
    safety = dict(motion_revision=MOTION, decision_period_s=period_s, static_tf=STATIC_TF)
    topology = dict(transport=TRANSPORT, robot_domains=ROBOT_DOMAINS, hq_revision=HQ_REVISION, **safety)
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
                         tb_t98=dict(transport=TRANSPORT, domain=ROBOT_DOMAINS[label], **safety)))
        configs.append(local)
    binding = run.file_bindings(configs)
    ready['exp02']['source_bindings'].update(binding)
    ready['coordination_variant']['source_sha256'].update(binding)
    validate_transport(ready)


def plan(task, manifest):
    # orders.prepare binds and snapshots these files alongside the original
    # sources, after runner_overlay has created the task-local controller.
    sources, save = batch.sources, run.save
    period = manifest['decision_period_s']

    def bound(config):
        return sources(config) + SOURCES + task_sources(task)

    def seal(path, value):
        if path.parent == task/'scenes':
            value['maximum_decisions'] = len(schedule_ns(period))
        elif path.parent == task/'workorders':
            value['scope'] = 'Waffle D0 exploration with local motion permission and staged route checks'
        elif path.parent == task/'prepared':
            seal_gateway(task, value, save, period)
        save(path, value)

    with (patch.multiple(run, TEMPLATE=TEMPLATE, save=seal),
          patch.multiple(batch, runner_overlay=lambda directory:overlay(directory, period), sources=bound)):
        original_plan(task, manifest)


def validate_order(task, slot, ready):
    validate_transport(ready)
    name = slot['identity']
    config = batch.condition(name)
    coord = ready['coordination_variant']
    bindings = ready['exp02']['source_bindings']
    business = task/'prepared'/f'{name}.business.json'
    required = [TEMPLATE, *SOURCES, *task_sources(task), task/'t98-runner.py', business,
                task/'observe'/LIBRARY,
                *(task/'prepared'/f'{name}.{robot}.json' for robot in ROBOT_DOMAINS),
                task/'shim/bwrap', task/'shim/python3', task/'shim/ros2']
    if ready['exp02']['baseline_template'] != run.relative(TEMPLATE):
        raise ValueError('Wrong baseline template')
    period = slot['decision_period_s']
    if (ready['tb_t98']['motion_revision'] != MOTION or slot['motion_revision'] != MOTION
            or ready['tb_t98']['static_tf'] != STATIC_TF or slot['static_tf'] != STATIC_TF
            or ready['tb_t98']['hq_revision'] != HQ_REVISION or slot['hq_revision'] != HQ_REVISION
            or ready['exp02']['native_contact_backend'] != BACKEND or slot['native_contact_backend'] != BACKEND
            or ready['tb_t98']['decision_period_s'] != period
            or ready['tb_t98']['startup_contract'] != contract(ready['startup_contract'], period)
            or not name.endswith('f1a2') or not config.items() <= ready['exp05_maps'].items()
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
    return dict(baseline=BASELINE, stop_revision=STOP, transport=TRANSPORT, retired=retired,
                motion_revision=MOTION, hq_revision=HQ_REVISION, static_tf=STATIC_TF, native_contact_backend=BACKEND,
                decision_period_s=slot['decision_period_s'])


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
        batch.main(safe=True)


if __name__ == '__main__':
    main()
