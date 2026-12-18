"""Install the Rooms H1.1 coordinator around the original F0 HQ startup."""

import os
from pathlib import Path
import sys


REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / 'net01'), str(REPO / 'tools/exp02')]

from tools.exp03.rooms_config import case_config


def main():
    import fixed_goal_bootstrap
    import fixed_startup
    from tools.exp03 import exploration_coordinator
    from tools.exp03.follow_path_guard import FollowPathSafetyClient

    directory, session, config = case_config(os.environ)
    if config['mode'] != 'exploration' or Path(os.environ['GZ01_CASE']) != directory:
        raise ValueError('Rooms HQ requires its released exploration case')
    safety = FollowPathSafetyClient(os.environ['NET01_A0_SAFETY_SOCKET'], session)
    original = fixed_startup.install_startup_gate

    def install(node, profile):
        startup = original(node, profile)
        exploration_coordinator.install(node, startup, safety=safety, config=config)
        return startup

    fixed_startup.install_startup_gate = install
    try:
        return fixed_goal_bootstrap.main()
    finally:
        fixed_startup.install_startup_gate = original


if __name__ == '__main__':
    main()
