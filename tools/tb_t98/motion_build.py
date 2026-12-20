"""Build the corrected drive and SLAM libraries in a work order, leaving BASE intact."""
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = REPO/'workspace/src'
PROJECT = '/project/workspace'
DRIVE = 'base01_diff_drive'
SLAM = 'slam_toolbox'
BINDINGS = {
    'motion/libbase01_diff_drive.so': f'{PROJECT}/build/{DRIVE}/libbase01_diff_drive.so',
    **{f'slam/{name}': f'{PROJECT}/build/{SLAM}/{name}' for name in (
        'libtoolbox_common.so', 'libmultirobot_slam_toolbox.so', 'multirobot_slam_toolbox_node')},
}
SOURCES = [Path(__file__).resolve(), HERE/'motion_guard.hpp', HERE/'motion.patch',
           SOURCE/DRIVE/'src/gazebo_ros_diff_drive.cpp',
           SOURCE/DRIVE/'include/base01_diff_drive/gazebo_ros_diff_drive.hpp',
           SOURCE/SLAM/'src/slam_toolbox_common.cpp',
           SOURCE/SLAM/'include/slam_toolbox/slam_toolbox_common.hpp']


def build(task):
    base = REPO.parents[1]/'base-01-econ'  # Host build only. ROS audit runs under /mnt.
    with TemporaryDirectory(dir=task) as tmp:
        root = Path(tmp)
        for package in (DRIVE, SLAM):
            shutil.copytree(SOURCE/package, root/'src'/package, symlinks=True)
            shutil.copytree(base/'workspace/build'/package, root/'build'/package, symlinks=True)
        shutil.copyfile(HERE/'motion_guard.hpp', root/'src'/DRIVE/'src/motion_guard.hpp')
        subprocess.run(['patch', '-p1', '--fuzz=0', '--batch', '-i', HERE/'motion.patch'],
                       cwd=root/'src', check=True)

        # Use the frozen compile flags and object dependencies. Force a rebuild
        # of the changed sources even when a copied object has a newer timestamp.
        for package, targets in ((DRIVE, ['base01_diff_drive/fast']),
                                 (SLAM, ['toolbox_common/fast', 'multirobot_slam_toolbox/fast',
                                         'multirobot_slam_toolbox_node/fast'])):
            destination = f'{PROJECT}/build/{package}'
            subprocess.run([
                '/usr/bin/bwrap', '--unshare-user', '--uid', '0', '--gid', '0', '--die-with-parent',
                '--ro-bind', base/'isolation/rootfs', '/', '--tmpfs', '/tmp', '--dev', '/dev',
                '--ro-bind', '/proc', '/proc', '--ro-bind', base, '/project',
                '--ro-bind', root/'src'/package, f'{PROJECT}/src/{package}',
                '--bind', root/'build'/package, destination, '--chdir', destination,
                '/usr/bin/env', '-i', 'PATH=/usr/bin:/bin', 'HOME=/tmp', 'LANG=C.UTF-8',
                'make', '-B', '-j1', *targets], check=True)
        for relative, target in BINDINGS.items():
            output = task/relative
            output.parent.mkdir(exist_ok=True)
            (root/Path(target).relative_to(PROJECT)).rename(output)
