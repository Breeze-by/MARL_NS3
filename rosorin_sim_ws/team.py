"""Plan a ROSOrin derivative of the released three-domain Light/ns-3 order."""
from contextlib import contextmanager
import os
from pathlib import Path
import shutil
import sys
from unittest.mock import patch
import xml.etree.ElementTree as ET

from drive.model import MASS, URDF, model

HERE = Path(__file__).resolve().parent
from host_paths import REPO
sys.path.insert(0, str(REPO))
from tools.tb_light import __main__ as light
from tools.tb_t98 import baseline
from tools.tb_comm.limits import replace_once
import recorder
from nav import native_order
os.chdir(REPO)

ARRIVAL = os.environ.get('ROSORIN_ARRIVAL', 'anchor')
if ARRIVAL not in ('baseline', 'anchor'):
    raise ValueError('ROSORIN_ARRIVAL must be baseline or anchor')
PLATFORM = dict(robot='ROSOrin_Mecanum', wheels=4, odometry='wheel encoders + IMU + EKF',
                arrival=ARRIVAL, xy_goal_tolerance_m=.10,
                controller='RotationShimController + DWB',
                driver='librosorin_drive.so', scan='lidar_frame', autonomous_vy=0.0,
                lidar='MS200 450 points 10 Hz 0.03-12 m', camera=None, mass_kg=MASS,
                simulation_estimates=['body inertia', 'wheel contact and slip',
                                      'motor acceleration and torque', 'sector timing and range noise'])
old_overlay, old_sources = baseline.overlay, baseline.task_sources
old_schedule, old_seal = baseline.schedule, baseline.seal_gateway
old_hold_overlay = light.hold.overlay
old_execute = baseline.execute
old_install_ports = light.install_ports


def install_ports(path, profile):
    from study import relay_fix, preflight_fix
    old_install_ports(path, profile)
    task = path.parents[1]
    # Hold and compact have already materialized the gateway's companion
    # modules. Apply the same fixes with and without full-session capture.
    gateway = task/'rosorin/radio_gateway.py'
    if not gateway.exists():
        shutil.copy2(REPO/'tools/tb_light/gateway.py',gateway)
        light.hold.update(gateway,[('from tools.tb_wifi import transport',
                                    'from tools.tb_wifi import transport, radio')])
    relay_fix.install(task)
    preflight_fix.install(task)
    # The gateway checks the same contract as the robot ports, in a separate
    # process. Bind one task-local uplink module for both in the boot namespace.
    uplink = task/'rosorin/uplink.py'
    shutil.copyfile(light.uplink.__file__, uplink)
    light.hold.update(uplink, [
        ("WHEELS = {('base_link','wheel_left_link'),('base_link','wheel_right_link')}",
         f"WHEELS = set({sorted(light.uplink.WHEELS)!r})")])
    light.hold.update(path, [
        ("ROBOT_EDGES = {('map','odom'), ('base_link','wheel_left_link'), ('base_link','wheel_right_link')}",
         "from tools.tb_light.uplink import WHEELS\nROBOT_EDGES = {('map','odom')} | WHEELS")])
    shim = task/'shim/bwrap'
    site = "            platform = Path(__file__).resolve().parents[1]/'rosorin'"
    shim.write_text(replace_once(shim.read_text(), site, site + """
            argv[pos:pos] = ['--ro-bind', str(platform/'uplink.py'), '/mnt/tools/tb_light/uplink.py',
                             '--ro-bind', str(platform/'radio_gateway.py'), '/mnt/tools/tb_light/gateway.py']"""))


def execute(task, slot):
    old_execute(task, slot)
    if (task/'rosorin/observe.py').is_file():
        recorder.verify(task, slot['identity'])


def hq_overlay(task, runner, mode):
    old_hold_overlay(task, runner, mode)
    # C91 only sees the sealed HQ entry. Keep computation on the received
    # snapshot and do not expose the host workspace to the business process.
    code = (task/'rosorin/allocator_fast.py').read_text()
    code = replace_once(code, 'def install():', 'def install_fast_f1():')
    site = '    install_c0 = route_admission.install_allocator'
    light.hold.update(task/'comm/hq.py', [
        ('def main():', code + '\n\ndef main():'),
        (site, '    install_fast_f1()\n' + site)])


def shared_overlay(task, period, mecanum):
    runner, shims = old_overlay(task, period)
    dst = task/'rosorin'
    dst.mkdir()
    recorder.overlay(task)
    native_order.install(task, mecanum)
    for source in ('team.py', 'recorder.py', 'allocator_fast.py'):
        shutil.copy2(HERE/source, dst/source)
    return runner, shims


def ordered_shutdown(launch):
    """Include ROSORIN's extra launch actions in the existing bounded teardown."""
    launch = replace_once(launch, 'ports, *, server_last=False, exit_order=EXIT_ORDER):',
                          'ports, *, localization_actions, server_last=False, exit_order=EXIT_ORDER):')
    launch = replace_once(launch, '    expected = {(r, program)', '''
    # Stop each filter after its consumers, before its data source. Track the
    # actual Node actions: these nine are not launched through ENDPOINT.
    exit_order = (*exit_order, 'ekf', 'imu_filter', 'raw_imu')
    central = ('/mnt/net01/bound_peer.py', '/mnt/net01/shared_navigation_map.py')
    expected = {(r, program)''')
    launch = replace_once(launch, 'for program in exit_order} | {None}',
                          'for program in exit_order} | {None, *central}')
    launch = replace_once(launch, '        queues.extend([[actions[r, program]',
                          '''        # The central domain has its own queue. All four queues
        # drain concurrently within the original Humble escalation deadline.
        queues.append([actions[program] for program in central])
        queues.extend([[actions[r, program]''')
    launch = replace_once(launch, '        elif cmd[2:3] == [ENDPOINT]', '''        elif event.action in localization_actions:
            live[event.action] = localization_actions[event.action]
        elif len(cmd) > 2 and cmd[2] in central:
            live[event.action] = cmd[2]
        elif cmd[2:3] == [ENDPOINT]''')
    return replace_once(launch, "                            server_last=config[",
                        "                            localization_actions=localization_actions, server_last=config[")


def overlay(task, period):
    runner, shims = shared_overlay(task, period, True)
    dst = task/'rosorin'
    for source in ('startup.py', 'rosorin.urdf', 'nav/configure.py'):
        shutil.copy2(HERE/source, dst/Path(source).name)
    for source in ('model.py','drive.cpp','vendor.urdf','ms200.cpp','description.py',
                   'CMakeLists.txt','build/librosorin_drive.so','build/librosorin_ms200.so'):
        target = dst/'drive'/source
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(HERE/'drive'/source, target)
    shutil.copytree(HERE/'drive/meshes', dst/'drive/meshes')
    vendor_dir = dst/URDF.relative_to(HERE)
    vendor_dir.mkdir(parents=True)
    for name in ('rosorin_old.xacro', 'rosorin.gazebo.xacro', 'mecanum.xacro'):
        shutil.copy2(URDF/name, vendor_dir/name)
    for name in ('fusion.py','vendor_ekf.yaml','raw_imu.py'):
        shutil.copy2(HERE/'nav'/name, dst/name)
    shutil.copytree(HERE/'nav/localization', dst/'localization')
    # The original runtime audit checks this fixed per-order path by inode and
    # digest. Keep an alias to the actual loaded ROSOrin plugin for that check.
    slot = task/'motion/libbase01_diff_drive.so'
    slot.unlink()
    os.link(dst/'drive/build'/PLATFORM['driver'], slot)

    robot = ET.fromstring(model(name='rosorin', dynamic_ns=True, use_ekf=True))
    sdf = ET.Element('sdf', version='1.6')
    sdf.append(robot)
    ET.ElementTree(sdf).write(dst/'rosorin.sdf', encoding='utf-8')

    launch = ordered_shutdown((REPO / baseline.LAUNCHER).read_text())
    if ARRIVAL == 'anchor':
        # /usr/local/src is an existing empty mount point in the sealed
        # rootfs. The nested robot chroot recursively binds /usr read-only.
        shutil.copytree(HERE/'nav/control/anchor', dst/'anchor',
                        ignore=shutil.ignore_patterns('build', '*.log'))
        site = "        SetEnvironmentVariable('ROS_DOMAIN_ID', str(ROBOT_DOMAINS[robot])),"
        launch = replace_once(launch, site, site + """
        SetEnvironmentVariable('AMENT_PREFIX_PATH', '/usr/local/src:' + os.environ['AMENT_PREFIX_PATH']),""")
    launch = replace_once(launch, '    def robot_node(**kwargs):', '''    spawns = {}

    def rosorin_model(source, destination, slip):
        import shutil
        if slip != 1e-5:
            raise ValueError("Unexpected wheel contact slip")
        shutil.copyfile('/media/rosorin.sdf', destination)
        return destination

    def robot_node(**kwargs):
        if kwargs['package'] == 'robot_state_publisher':
            del kwargs['arguments']
            kwargs['parameters'].append({'robot_description': Path('/media/rosorin.urdf').read_text()})''')
    site = "        if kwargs['package'] == 'gazebo_ros':"
    launch = replace_once(launch, site, site + """
            if kwargs['executable'] == 'spawn_entity.py':
                args = kwargs['arguments']
                spawns[args[args.index('-entity') + 1]] = action""")
    launch = replace_once(launch, 'patch.multiple(base._frozen, Node=robot_node,',
                          'patch.multiple(base._frozen, tire_slip_model=rosorin_model, Node=robot_node,')
    launch = replace_once(launch, '        actions = original.launch_setup(context)', '''        actions = original.launch_setup(context)
    import runpy
    runpy.run_path('/media/configure.py')['adapt'](case)
    runpy.run_path('/media/startup.py')['defer_spawn'](
        actions, spawns['tb1'], case, config['network']['session_id'])
    # Keep the sensor pipeline upstream of the existing R92 odometry bridge.
    # Each filter uses only its own namespaced wheel, inertial and TF data.
    localization = runpy.run_path('/media/fusion.py')['localization']
    # Follow the existing per-robot spawn sequence. Avoid starting all nine
    # extra R92 participants together with the gateway and time controller.
    localization_actions = {}
    for robot in ROBOT_DOMAINS:
        nodes = localization('/'+robot, [('/tf','tf'),('/tf_static','tf_static')])
        raw_imu, imu_filter, ekf = nodes
        localization_actions.update({raw_imu: (robot,'raw_imu'), imu_filter: (robot,'imu_filter'),
                                     ekf: (robot,'ekf')})
        actions.insert(0, RegisterEventHandler(OnProcessStart(
            target_action=spawns[robot], on_start=nodes)))''')
    launch = replace_once(launch, "['adapt'](case)", f"['adapt'](case, arrival={ARRIVAL!r})")
    compile(launch, 'isolated_launch.py', 'exec')
    (dst/'isolated_launch.py').write_text(launch)

    shim = task/'shim/bwrap'
    site = "            shim = '/mnt/'"
    if ARRIVAL == 'anchor':
        shim.write_text(replace_once(shim.read_text(), site, """            anchor_dir = Path(__file__).resolve().parents[1]/'rosorin/anchor/install'
            argv[pos:pos] = ['--ro-bind', str(anchor_dir), '/usr/local/src']
""" + site))
    shim.write_text(replace_once(shim.read_text(), site, """            platform = Path(__file__).resolve().parents[1]/'rosorin'
            argv[pos:pos] = ['--ro-bind', str(platform), '/media',
                             '--ro-bind', str(platform/'isolated_launch.py'), '/mnt/tools/tb_t98/isolated_launch.py']
""" + site))
    light.hold.update(runner, [
        ("        monitor.watch_ports(observer)", """        monitor.watch_ports(observer)
        import runpy
        startup = runpy.run_path('/media/startup.py')['Startup'](
            observer, ready['network']['session_id'])"""),
        ("            if launch.poll() is not None or bag.poll() is not None:",
         """            startup.poll()
            if launch.poll() is not None or bag.poll() is not None:"""),
        ("            observer.capture_tf_state('preflight_failure')",
         """            startup.poll('failed')
            observer.capture_tf_state('preflight_failure')"""),
        ("        observer.capture_tf_state('preflight_ready')",
         """        startup.poll('ready')
        observer.capture_tf_state('preflight_ready')"""),
        ("Path('/project/workspace/install/base01_diff_drive/lib')/expected", "Path('/media/drive/build')/expected"),
        ("observer.record_loaded_driver(args.directory/'launch.log', args.drive_plugin)",
         "observer.record_loaded_driver(args.directory/'launch.log', 'librosorin_drive.so')")])
    return runner, shims


def seal(task, order, save, period):
    old_seal(task, order, save, period)
    ready = order['ready']
    ready['rosorin'] = PLATFORM
    ready['expected_effective_robot_sha256'] = baseline.run.digest(task/'rosorin/rosorin.sdf')
    ready['purpose'] = ready['formal_checkpoint']['scope'] = 'ROSOrin Mecanum F1+A2+C0 simulation, three isolated robot domains'



def schedule(*args, **options):
    return dict(old_schedule(*args, **options), rosorin=PLATFORM)


def sources(task):
    # tbd2001 contributes only the released build inputs during planning.
    return [*old_sources(task), *sorted(p for p in (task/'rosorin').rglob('*') if p.is_file())]


@contextmanager
def platform():
    with (native_order.bindings(),
          patch.object(light, 'install_ports', install_ports),
          patch.object(light.hold, 'overlay', hq_overlay),
          patch.object(light.hold.stable.study.managed, 'released_schedule', schedule),
          patch.multiple(baseline, overlay=overlay, seal_gateway=seal, task_sources=sources, execute=execute)):
        yield


if __name__ == '__main__':
    with platform():
        light.main()
