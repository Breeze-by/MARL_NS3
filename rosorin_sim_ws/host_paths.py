"""Locate the MARL_NS3 checkout and the lab's external ROS installation."""
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parent
if WORKSPACE == Path('/media'):  # Inside ros.sh.
    REPO = Path('/mnt')
    BASE = Path('/project')
else:
    # MARL_NS3 may be a symlink to net-01d/workspace. Resolve the physical
    # checkout while allowing an unpacked ROSORIN archive alongside it.
    parent = WORKSPACE.parent
    REPO = parent if (parent/'net01').is_dir() else (parent/'MARL_NS3').resolve()
    BASE = next((p/'base-01-econ' for p in WORKSPACE.parents
                 if (p/'base-01-econ').is_dir()), parent/'base-01-econ')

if __name__ == '__main__':
    print(WORKSPACE, REPO, BASE, sep='\n')
