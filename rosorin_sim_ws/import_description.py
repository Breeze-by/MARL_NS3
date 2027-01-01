"""Restore the ROSOrin model from a trusted vendor ROS2/src.zip without running it."""
import argparse
from pathlib import Path
from shutil import copyfileobj
from tempfile import TemporaryDirectory
from zipfile import ZipFile


# Only these fixed names are used as filesystem paths, never archive-supplied paths.
FILES = """
package.xml setup.cfg setup.py resource/rosorin_description rosorin_description/__init__.py
launch/display.launch.py launch/robot_description.launch.py launch/rviz.launch.py
meshes/base_link_ack.stl meshes/base_link_diff.stl meshes/base_link_mec.stl
rviz/view.rviz test/test_copyright.py test/test_flake8.py test/test_pep257.py
urdf/acker.xacro urdf/ascamera.xacro urdf/dabai.xacro urdf/differential.xacro
urdf/materials.xacro urdf/mecanum.xacro urdf/rosorin.xacro urdf/rosorin.gazebo.xacro
urdf/rosorin_old.xacro
""".split()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path, help='Vendor ROS2/src.zip')
    args = parser.parse_args()
    src = Path(__file__).resolve().parent / 'src'
    target = src / 'rosorin_description'
    if src.is_symlink() or target.is_symlink() or target.exists():
        parser.error(f'Refusing to follow a symlink or overwrite {target}')
    src.mkdir(exist_ok=True)
    with ZipFile(args.archive) as archive, TemporaryDirectory(dir=src) as tmp:
        package = Path(tmp) / target.name
        for name in FILES:
            member = 'src/src/simulations/rosorin_description/' + name
            dest = package / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            with archive.open(member) as source, dest.open('xb') as output:
                copyfileobj(source, output)
        package.rename(target)
    print(f'Imported {len(FILES)} files into {target}')


if __name__ == '__main__':
    main()
