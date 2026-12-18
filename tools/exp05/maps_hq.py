"""Use the EXP-02 F0/C0 HQ, replacing only L6 on the non-A0 arms."""

from functools import partial
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / 'net01'), str(REPO / 'net01/room_coordination'),
                str(REPO / 'tools/exp02'), str(REPO / 'workspace/src/multi_robot_exploration')]


def main():
    import fixed_goal_bootstrap

    ready = json.loads(Path(os.environ['EXP02_READY']).read_text())
    order = json.loads(Path(os.environ['EXP02_WORKORDER']).read_text())
    config = ready['exp05_maps']
    session = ready['network']['session_id']
    if (order['mode'] != 'exploration' or config != order['exp05_maps']
            or os.environ['BASE26_MAP'] != config['map'] or str(session) != os.environ['NET01_SESSION_ID']):
        raise ValueError('EXP-05 assignment, map or session differs from the released exploration order')
    variant = config['assignment_variant']
    if variant == 'A0':
        return fixed_goal_bootstrap.main()
    if variant not in ('A1', 'A2', 'A3'):
        raise ValueError('Unknown EXP-05 assignment variant')

    import plain_selector
    from tools.exp05.rooms_hq import install_selector

    # Reuse only the PolicyTrace installer. No H1.1 dispatch or relay.
    installer = partial(install_selector, variant=variant, session=session)
    with patch.object(plain_selector, 'install_plain_selector', installer):
        return fixed_goal_bootstrap.main()


if __name__ == '__main__':
    main()
