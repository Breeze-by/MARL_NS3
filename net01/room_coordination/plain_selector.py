"""Deterministic comparator on the same received observations and joint masks as PPO."""

import math
import os

from multi_robot_exploration.allocation import JointAction
from multi_robot_exploration.joint import slot_mask, slot_to_choice


REVISION = 'room-observed-gain-rate-v1'
REFERENCE_SPEED_M_S = .26
ALLOCATION_PERIOD_SIM_S = 5.
OVERLAP_RADIUS_M = 2.


def joint_choices(observation, prefix=()):
    row = len(prefix)
    if row == len(observation['robots']):
        yield prefix
        return
    for slot, legal in enumerate(slot_mask(observation, row, prefix)):
        if legal:
            yield from joint_choices(observation, (*prefix, slot_to_choice(slot)))


def joint_utility(observation, choices):
    selected = [observation['candidates'][choice] for choice in choices if choice >= 0]
    frontiers = [candidate.get('shared_frontier_position', candidate['position']) for candidate in selected]
    owned = [robot['target'] for robot in observation['robots']
             if robot['state'] in ('active', 'pending') and robot['target'] is not None]
    utility = 0.
    for index, (candidate, frontier) in enumerate(zip(selected, frontiers)):
        # This is a proximity proxy using received frontier and target coordinates.
        other_frontiers = frontiers[:index] + frontiers[index + 1:]
        clearance = min((math.dist(frontier, point) for point in owned + other_frontiers),
                        default=OVERLAP_RADIUS_M)
        marginal_fraction = min(clearance / OVERLAP_RADIUS_M, 1.)
        distance = candidate['path_cost_estimate_m'] + candidate.get('remaining_shared_path_m', 0.)
        # Nominal upper speed and one allocation period estimate effort. This
        # does not predict the Nav2 route, recovery duration, or unseen area.
        duration = ALLOCATION_PERIOD_SIM_S + distance / REFERENCE_SPEED_M_S
        utility += candidate['information_gain_proxy_m2'] * marginal_fraction / duration
    return utility


def select_joint(observation):
    legal = tuple(joint_choices(observation))
    # Enumeration follows original slot order. max preserves its first tie.
    utility, choices = max(((joint_utility(observation, action), action) for action in legal), key=lambda row: row[0])
    return JointAction(observation['decision_id'], observation['map_version'], choices), utility, len(legal)


class ObservedGainRatePolicy:
    def __init__(self, node):
        self.node = node

    def select(self, observation):
        action, utility, count = select_joint(observation)
        self.node.record(dict(kind='room_plain_selector_action', sim=self.node.now(), revision=REVISION,
                              decision_id=action.decision_id, choices=action.choices,
                              utility_m2_per_sim_s=utility, legal_joint_assignments=count))
        return action


def install_plain_selector(node):
    """Reuse the original no-forward recorder in an admitted strict HQ owner."""
    trace = node.policy
    if node.arm != 'rl' or trace.arm != 'rl' or trace.calls != 0:
        raise RuntimeError('Install the room comparator before the first decision of the admitted RL HQ')
    trace.policy = ObservedGainRatePolicy(node)
    trace.arm = 'traditional'
    node.record(dict(kind='room_plain_selector_applied', sim=node.now(), revision=REVISION, pid=os.getpid(),
                     reference_speed_m_s=REFERENCE_SPEED_M_S, allocation_period_sim_s=ALLOCATION_PERIOD_SIM_S,
                     overlap_radius_m=OVERLAP_RADIUS_M))
