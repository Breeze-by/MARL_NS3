"""Explicit trial-only V2 room controller over the same literal A0 reference."""

import os
from pathlib import Path
import sys


def main():
    repo = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(repo / path) for path in ('net01', 'workspace/gz01',
                                                'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    from execution_profile import WALL_TRANSPORT_PROFILE_ID
    from multi_robot_exploration.allocation import Allocator
    from room_candidate_admission import install as install_candidates
    from room_seed_route import install as install_seed_route
    from shared_navigation_map import ACTIVE_ROUTE_VERSION, SEED_ROUTE_ENV, SEED_ROUTE_VERSION, selected

    if (os.environ.get('NET01_DIRECT_REFERENCE') != '1'
            or os.environ.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID
            or selected(os.environ) != ACTIVE_ROUTE_VERSION
            or os.environ.get(SEED_ROUTE_ENV) != SEED_ROUTE_VERSION):
        raise RuntimeError('The room V2 trial requires the literal ROS-direct four-arm V4 reference')
    install_seed_route()
    install_candidates(Allocator)
    return exploration_controller_bootstrap.main()


if __name__ == '__main__':
    main()
