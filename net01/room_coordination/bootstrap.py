"""Explicit A0 navigation coordination and selector comparison over V4."""

import os
from pathlib import Path
import sys


def main():
    repo = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(repo / path) for path in ('net01', 'workspace/gz01',
                                                'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    import shared_navigation_map
    from execution_profile import WALL_TRANSPORT_PROFILE_ID
    from multi_robot_exploration.allocation import Allocator
    from plain_selector import install_plain_selector
    from route_admission import attach, install_allocator

    env = os.environ
    selection = env.get('RC24_SELECTION')
    if (selection not in ('ppo', 'plain') or env.get('RC24_MAP') not in ('Rooms6101', 'pillar-pocket-gallery')
            or env.get('NET01_DIRECT_REFERENCE') != '1'
            or env.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID
            or shared_navigation_map.selected(env) != shared_navigation_map.ACTIVE_ROUTE_VERSION
            or env.get(shared_navigation_map.SEED_ROUTE_ENV) != shared_navigation_map.SEED_ROUTE_VERSION):
        raise RuntimeError('Expected the exact Rooms6101 or pillar ROS-direct V4 trial configuration')

    install_allocator(Allocator)
    original = shared_navigation_map.install_hq

    def install_coordinated_hq(node, revision):
        original(node, revision)
        attach(node)
        if selection == 'plain':
            install_plain_selector(node)

    shared_navigation_map.install_hq = install_coordinated_hq
    return exploration_controller_bootstrap.main()


if __name__ == '__main__':
    main()
