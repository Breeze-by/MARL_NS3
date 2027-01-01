"""Use a separate, torque-limited parking driver in selected Gazebo tests only.

Inside ros.sh:
  python3 -m drive.parking new-dir build
  python3 -m drive.parking new-dir response new-dir/standard 1.2 sor0.9
  python3 -m drive.parking new-dir drift new-dir/idle 600 sor0.9 0
  python3 -m drive.parking new-dir meeting --near-m 0.50 --solver sor0.9
"""
from pathlib import Path
import runpy
import shutil
import subprocess
import sys

from drive import model

SOURCE = Path(__file__).parent
TESTS = {'response': 'drive.response', 'drift': 'drive.drift', 'meeting': 'nav.meeting',
         'scenes': 'nav.scenes', 'qualify': 'nav.qualify'}


def build(out):
    out.mkdir(exist_ok=out==SOURCE/'parking-build')
    for name in ('CMakeLists.txt', 'drive.cpp', 'ms200.cpp'):
        shutil.copyfile(SOURCE/name, out/name)
    subprocess.run(['patch', '-p0', '-i', SOURCE/'parking.patch'], cwd=out, check=True)
    subprocess.run(['cmake', '-S', '.', '-B', 'build', '-DCMAKE_BUILD_TYPE=Release'],
                   cwd=out, check=True)
    subprocess.run(['cmake', '--build', 'build', '--target', 'rosorin_drive', '-j2'],
                   cwd=out, check=True)


def run(out, name, args):
    # Only the drive library path changes in the generated vehicle model.
    # Each test retains its command stream, observers and original stop checks.
    driver = (out/'build/librosorin_drive.so').resolve(strict=True)
    original = model.model

    def vehicle(*a, **kw):
        sdf = original(*a, **kw)
        previous = 'filename="/media/drive/build/librosorin_drive.so"'
        if sdf.count(previous) != 1:
            raise ValueError('Expected one simulation drive plugin')
        return sdf.replace(previous, f'filename="{driver}"')

    model.model = vehicle
    sys.argv = [TESTS[name], *args]
    runpy.run_module(TESTS[name], run_name='__main__')


if __name__ == '__main__':
    directory = Path(sys.argv[1]).resolve()
    if sys.argv[2] == 'build':
        build(directory)
    else:
        run(directory, sys.argv[2], sys.argv[3:])
