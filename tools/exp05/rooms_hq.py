"""Replace only the L6 installer in the F0, C0, H1.1 Rooms bootstrap."""

from functools import partial
import os
from pathlib import Path
import sys
from unittest.mock import patch


REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO), str(REPO / 'net01/room_coordination'),
                str(REPO / 'workspace/src/multi_robot_exploration')]
from tools.exp03 import rooms_hq
from tools.exp03.rooms_config import case_config
from tools.exp05.assignment import select_joint


REVISION = 'exp05-f0-c0-v1'


class AssignmentPolicy:
    def __init__(self, node, variant, session):
        self.node = node
        self.variant = variant
        self.session = session

    def select(self, observation):
        if observation.get('joint_assignment_rule') != 'maximum-participation-v1':
            raise ValueError('EXP-05 requires the original maximum-participation joint rule')
        action, audit = select_joint(observation, self.variant)
        self.node.record(dict(kind='exp05_selector_action', sim=self.node.now(), revision=REVISION,
                              session_id=self.session, decision_id=action.decision_id,
                              map_version=action.map_version, **audit))
        return action


def install_selector(node, *, variant, session):
    # Same admission and no-forward PolicyTrace branch as install_plain_selector.
    trace = node.policy
    if node.arm != 'rl' or trace.arm != 'rl' or trace.calls != 0:
        raise RuntimeError('Install EXP-05 on the original HQ recorder before the first decision')
    trace.policy = AssignmentPolicy(node, variant, session)
    trace.arm = 'traditional'
    node.record(dict(kind='exp05_selector_applied', sim=node.now(), revision=REVISION,
                     session_id=session, variant=variant, pid=os.getpid()))


def main():
    import plain_selector

    _, session, config = case_config(os.environ)
    variant = config['assignment_variant']
    if (variant not in ('A1', 'A2', 'A3') or 'frontier_variant' in config
            or config['execution'] != 'nav_lease' or not config['local_transit']):
        raise ValueError('EXP-05 requires a sealed A1/A2/A3 F0 Rooms transit case')
    # fixed_goal_bootstrap imports this symbol inside main. The original
    # route installer and PolicyTrace remain in place. Do not also run A0.
    installer = partial(install_selector, variant=variant, session=session)
    with patch.object(plain_selector, 'install_plain_selector', installer):
        return rooms_hq.main()


if __name__ == '__main__':
    main()
