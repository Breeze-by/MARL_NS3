"""Admit the three frozen navigation A0 fixtures to the tested selector and coordination."""

import os
from pathlib import Path
import sys


def main():
    repo = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(repo / path) for path in ('net01', 'net01/room_coordination', 'workspace/gz01',
                                                'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    import shared_navigation_map
    from execution_profile import WALL_TRANSPORT_PROFILE_ID
    from multi_robot_exploration.allocation import Allocator
    from plain_selector import install_plain_selector
    from route_admission import attach, install_allocator

    env = os.environ
    allowed = ('Rooms6101-Wide-v1', 'Zigzag-Baffle-Wide-v1', 'pillar-pocket-gallery')
    if (env.get('BASE26_SELECTION') != 'plain' or env.get('BASE26_MAP') not in allowed
            or env.get('NET01_DIRECT_REFERENCE') != '1'
            or env.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID
            or shared_navigation_map.selected(env) != shared_navigation_map.ACTIVE_ROUTE_VERSION
            or env.get(shared_navigation_map.SEED_ROUTE_ENV) != shared_navigation_map.SEED_ROUTE_VERSION):
        raise RuntimeError('Expected a prespecified A0 fixture with original V4 and the tested simple selector.')

    install_allocator(Allocator)
    original = shared_navigation_map.install_hq

    def install_coordinated_hq(node, revision):
        original(node, revision)
        attach(node)
        install_plain_selector(node)

    shared_navigation_map.install_hq = install_coordinated_hq
    return exploration_controller_bootstrap.main()


if __name__ == '__main__':
    main()
