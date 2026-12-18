"""Install the same audited EXP-04 L5 generator in a sealed Rooms pilot."""

import os
from pathlib import Path
import sys
from unittest.mock import patch


REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / 'net01/room_coordination'),
                str(REPO / 'workspace/src/multi_robot_exploration')]
from tools.exp03 import rooms_hq
from tools.exp03.rooms_config import case_config


def main():
    import route_admission
    from tools.exp04 import adapter

    _, _, config = case_config(os.environ)
    variant = config['frontier_variant']
    if variant not in ('F1', 'F2') or config['execution'] != 'nav_lease':
        raise ValueError('EXP-04 requires the sealed F1 or F2 Rooms transit profile')
    original = route_admission.install_allocator

    def install(allocator):
        original(allocator)
        adapter.install_allocator(allocator, variant)

    # fixed_goal_bootstrap imports the C0 installer at startup, before
    # candidate_clearance wraps the resulting allocator instance.
    with patch.object(route_admission, 'install_allocator', install):
        return rooms_hq.main()


if __name__ == '__main__':
    main()
