"""Keep the v2 coordination on the original deterministic CPU PPO branch."""

import os
from pathlib import Path
import sys


def main():
    repo = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(repo/path) for path in ('net01', 'net01/room_coordination', 'workspace/gz01',
                                               'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    import shared_navigation_map
    from execution_profile import WALL_TRANSPORT_PROFILE_ID
    from multi_robot_exploration.allocation import Allocator
    from multi_robot_exploration.ppo import ActorCritic
    from route_admission import attach, install_allocator

    env = os.environ
    allowed = ('Rooms6101-Wide-v1', 'Zigzag-Baffle-Wide-v1', 'pillar-pocket-gallery')
    if (env.get('BASE26_SELECTION') != 'ppo' or env.get('BASE26_MAP') not in allowed
            or env.get('NET01_DIRECT_REFERENCE') != '1' or env.get('NET01_EXECUTION_PROFILE') != WALL_TRANSPORT_PROFILE_ID
            or shared_navigation_map.selected(env) != shared_navigation_map.ACTIVE_ROUTE_VERSION
            or env.get(shared_navigation_map.SEED_ROUTE_ENV) != shared_navigation_map.SEED_ROUTE_VERSION):
        raise RuntimeError('Expected an exact frozen direct A0 PPO fixture.')
    install_allocator(Allocator)
    original = shared_navigation_map.install_hq

    def install_coordinated_hq(node, revision):
        original(node, revision)
        attach(node)
        trace = node.policy
        model = trace.policy.model
        if (node.arm != 'rl' or trace.arm != 'rl' or trace.calls != 0 or type(model) is not ActorCritic
                or model.training or {parameter.device.type for parameter in model.parameters()} != {'cpu'}):
            raise RuntimeError('The original frozen CPU PPO branch is not active before its first action.')
        node.record(dict(kind='base26_frozen_ppo_applied', revision='frozen-ppo-v1.1.0',
            pid=os.getpid(), sim=node.now(), device='cpu', evaluation_mode=True, model_class=type(model).__name__))

    shared_navigation_map.install_hq = install_coordinated_hq
    return exploration_controller_bootstrap.main()


if __name__ == '__main__':
    main()
