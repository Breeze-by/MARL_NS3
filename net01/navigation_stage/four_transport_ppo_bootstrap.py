"""Run the frozen stage-v2 CPU PPO and route coordination over four transports."""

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
    from multi_robot_exploration.ppo import ActorCritic
    from navigation_stage.four_transport_contract import validate_environment
    from route_admission import attach, install_allocator

    env = os.environ
    if env.get('BASE26_SELECTION') != 'ppo' or env.get('BASE26_MAP') != 'Rooms6101-Wide-v1':
        raise ValueError('The four-transport stage-v2 HQ requires the Rooms6101-Wide-v1 PPO fixture')
    validate_environment(env, headquarters=True)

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
