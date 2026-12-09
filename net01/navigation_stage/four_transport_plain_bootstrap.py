"""Run the frozen stage-v2 plain selector and route coordination over four transports."""

import os
from pathlib import Path
import sys


def main():
    repo = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(repo / path) for path in ('net01', 'net01/room_coordination', 'workspace/gz01',
                                                'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    import shared_navigation_map
    from multi_robot_exploration.allocation import Allocator
    from navigation_stage.four_transport_contract import validate_environment
    from plain_selector import install_plain_selector
    from route_admission import attach, install_allocator

    env = os.environ
    if env.get('BASE26_SELECTION') != 'plain' or env.get('BASE26_MAP') != 'Rooms6101-Wide-v1':
        raise ValueError('The four-transport stage-v2 HQ requires the Rooms6101-Wide-v1 plain fixture')
    validate_environment(env, headquarters=True)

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
