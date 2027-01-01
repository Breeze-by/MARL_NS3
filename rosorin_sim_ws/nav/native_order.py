"""Bind the ROSOrin Fast DDS build in the host, sandbox and separate audit."""
from contextlib import contextmanager
import json
from pathlib import Path
import shutil
import sys
from unittest.mock import patch

if __name__ == '__main__':
    sys.path.insert(0, '/mnt')

from tools.tb_stable import native

DDS = 'local-runs/rosorindds1/libfastrtps.so.2.6.12'
NAVIGATOR = '/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator'
CONTROL = ('libcontroller_server_core.so', 'libnav2_rotation_shim_controller.so')


@contextmanager
def witnesses():
    # Apply the same launch-parent and per-robot PID checks to BT and planner.
    planners = native.planners

    def nodes(case):
        result = planners(case)
        with patch.object(native, 'PLANNER', NAVIGATOR):
            result.update({'bt_' + k: v for k, v in planners(case).items()})
        return result

    with patch.multiple(native, DDS=DDS, planners=nodes):
        yield


def capture(case, session):
    with witnesses():
        native.capture(case, session)
    with patch.object(native, 'PLANNER', '/opt/ros/humble/lib/nav2_controller/controller_server'):
        pids = native.planners(case)
    control = case.parent/'rosorin/control'
    loaded = {}
    for robot, pid in pids.items():
        entries = Path(f'/proc/{pid}/maps').read_text().splitlines()
        loaded[robot] = {lib: native.mapping(entries, control/lib)
                         for lib in CONTROL if (control/lib).exists()}
    anchor = case.parent/'rosorin/anchor/install/lib/librosorin_anchor.so'
    if anchor.exists():
        for robot, pid in native.planners(case).items():
            entries = Path(f'/proc/{pid}/maps').read_text().splitlines()
            loaded[robot][anchor.name] = native.mapping(entries, anchor)
    with (case/'nav2-control.json').open('x') as stream:
        json.dump(dict(session=session, loaded=loaded), stream, indent=2)


def install(task, mecanum=True):
    from tools.tb_hold.__main__ import update
    dst = task/'rosorin'
    shutil.copy2(__file__, dst/'native_order.py')
    update(dst/'observe.py', [('splitlines(), native.DDS)', f'splitlines(), {DDS!r})')])
    # The clock coordinator is also a separate R92 process.
    shim = task/'shim/bwrap'
    site = "        sidecar = '/mnt/net01/time_controller.py'"
    from tools.tb_comm.limits import replace_once
    control = dst/'control'
    control.mkdir()
    source = Path(__file__).parent/'control'
    for name in ('CMakeLists.txt','controller_server.cpp','shim.cpp'):
        shutil.copy2(source/name, control/name)
    libs = CONTROL if mecanum else CONTROL[:1]
    for lib in libs:
        shutil.copy2(source/'build'/lib, control/lib)
    anchor = "            shim = '/mnt/'"
    shim.write_text(replace_once(shim.read_text(), anchor, f"""            for lib in {libs!r}:
                src = Path(__file__).resolve().parents[1]/'rosorin/control'/lib
                argv[pos:pos] = ['--ro-bind', str(src), '/opt/ros/humble/lib/'+lib]
""" + anchor))
    shim.write_text(replace_once(shim.read_text(), site, site + f"""
        if sidecar in argv:
            argv[pos:pos] = ['--ro-bind', str(repo/{DDS!r}), {native.MOUNTS[DDS]!r}]"""))


@contextmanager
def bindings(mecanum=True):
    from tools.tb_light import __main__ as light
    from tools.tb_hold.__main__ import update
    from tools.tb_stable import __main__ as stable
    overlay, invoke = native.overlay, stable.base.invoke
    mounts = dict(native.MOUNTS)
    mounts[DDS] = mounts.pop(native.DDS)
    lib = native.ROOT/DDS
    sources = [p for p in stable.SOURCES if p != native.ROOT/native.DDS]
    sources += [lib, lib.parent/'build.sh', lib.parent/'endpoint.patch']

    launch = light.launch

    def wheel_launch(profile, rest):
        if not mecanum:
            return launch(profile, rest)
        # The audit runs this task's own native_order.py and drive/model.py.
        # Historical orders predate the four-wheel port overlay.
        if '--task' in rest and 'plan' not in rest:
            task = native.ROOT/'local-runs'/rest[rest.index('--task') + 1]
            if not (task/'rosorin/uplink.py').is_file():
                return launch(profile, rest)
        from drive.model import WHEELS
        edges = {('base_link', name + '_link') for name in WHEELS}
        with patch.object(light.uplink, 'WHEELS', edges):
            return launch(profile, rest)

    def mounted(task, runner):
        overlay(task, runner)
        update(runner, [('        from tools.tb_stable.native import capture',
                         "        import runpy\n        capture = runpy.run_path('/media/native_order.py')['capture']")])

    def audit(cmd, log):
        if cmd[:3] == ['bash', 'net01/ros-python.sh', '-m'] and cmd[4:5] == ['--evaluate']:
            script = Path(cmd[6]).parent/'rosorin/native_order.py'
            cmd = [*cmd[:2], str(script), *cmd[3:]]
        return invoke(cmd, log)

    with (witnesses(), patch.object(light, 'launch', wheel_launch),
          patch.multiple(native, MOUNTS=mounts, overlay=mounted),
          patch.object(stable, 'SOURCES', sources), patch.object(stable.base, 'invoke', audit)):
        yield


if __name__ == '__main__':
    from importlib import import_module
    entry = import_module(sys.argv.pop(1) + '.__main__')
    with bindings(mecanum=(Path(__file__).parent/'drive/model.py').is_file()):
        sys.exit(entry.main())
