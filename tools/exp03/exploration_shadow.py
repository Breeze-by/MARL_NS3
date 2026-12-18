"""Offline S01 resource-admission audit for the original F0 / ObservedGainRate.

The local route is a proposal. Native NavigateToPose can replace it at any
time, so this sidecar has no send/lease-publication hook. Its restricted
observation and action are counterfactual inputs for offline allocator tests.

A live gate needs local authority over every replacement path and recovery
before either can move into the resource. A preflight ComputePathToPose goal
does not bind the subsequent NavigateToPose path. After local enforcement,
reuse the original UUID lifecycle and hold the lease through terminal until
fresh common poses confirm clearance, including when a robot parks in it.
"""

from collections import defaultdict
from dataclasses import dataclass

from multi_robot_exploration.allocation import WAIT, JointAction, frozen
from multi_robot_exploration.joint import choice_to_slot, slot_mask

from .resource_leasing import FRAME, footprint_gap, swept_path_touches


RESOURCE = 'intersection'
BOUNDS = (-.30, -.30, .30, .30)


def observe_routes(allocator, *, capture_local_routes=False):
    """Capture only routes that the reviewed F0/C0 call actually reconstructs.

    Run under exclusive HQ ownership. The C0 compiled method
    has private globals, even when wrapped by the instance geometry scope.
    Where F0 requests only costs, no path is inferred from them.
    """
    namespace = type(allocator).get_observation.__globals__
    if namespace.get('REVISION') != 'room-counterflow-v1':
        raise ValueError('Route capture requires the original compiled F0/C0 observation')
    original = namespace['grid_route']
    factory = allocator.active_route_guard
    captured = defaultdict(set)

    def observe_if_unguarded():
        guard = factory() if factory is not None else None
        if guard is not None:
            return guard
        # F0 computes the same local distances with predecessors retained.
        # The compiled C0 hook sees only already-selected valid candidates.
        # Returning True adds no veto or mask change; grid_route below records
        # the actual local predecessor chain, never a start-to-goal estimate.
        return lambda candidate, route: True

    def grid_route(*args):
        result = original(*args)
        points = tuple(tuple(point) for point in result)
        captured[points[0], points[-1]].add(points)
        return result

    namespace['grid_route'] = grid_route
    try:
        if capture_local_routes:
            allocator.active_route_guard = observe_if_unguarded
        observation = allocator.get_observation()
    finally:
        if capture_local_routes:
            allocator.active_route_guard = factory
        namespace['grid_route'] = original

    starts = {row['id']: tuple(row['pose'][:2]) for row in observation['robots'] if row['pose'] is not None}
    routes = []
    for candidate in observation['candidates']:
        witnesses = captured.get((starts.get(candidate['robot']), candidate['position']), ())
        routes.append(next(iter(witnesses)) if len(witnesses) == 1 else None)
    return observation, tuple(routes)


def classify_route(points):
    """Classify the complete observed F0 polyline with a swept-radius margin."""
    if not points:
        return 'unknown'
    return 'touches' if swept_path_touches(BOUNDS, points) else 'clear'


def occupants_from_common_poses(poses):
    """Use only an independently freshness-checked common ROS pose snapshot."""
    if poses is None:
        return None
    return frozenset(robot for robot, xy in poses.items() if footprint_gap(BOUNDS, xy) <= 0)


@dataclass(frozen=True)
class ShadowDecision:
    observation: object
    action: JointAction
    events: tuple


def shadow_admission(observation, intent, routes, occupants, holder=None):
    """Replay a pre-dispatch veto without retargeting or inventing a live lease.

    `intent` comes from the original selector on the unmodified observation.
    At most its selected indexes remain visible to apply: simply substituting
    WAIT while other indexes are legal would violate the frozen action mask.
    `holder` and `occupants` are offline inputs, with None occupants meaning
    occupancy unknown. Later Nav2 paths are outside this shadow decision.
    """
    if (intent.decision_id != observation['decision_id'] or intent.map_version != observation['map_version']
            or len(intent.choices) != len(observation['robots']) or len(routes) != len(observation['candidates'])):
        raise ValueError('Intent, candidates and routes must share one decision snapshot')
    for row, choice in enumerate(intent.choices):
        if not -2 <= choice < len(routes) or not slot_mask(observation, row, intent.choices[:row])[choice_to_slot(choice)]:
            raise ValueError('Original intent violates the F0 joint mask')

    events, masks, choices = [], [], []
    for robot, mask, choice in zip(observation['robots'], observation['action_mask'], intent.choices, strict=True):
        reason = outcome = classification = None
        route = routes[choice] if choice >= 0 else None
        admitted = choice
        if choice >= 0:
            classification = classify_route(route)
            if classification == 'unknown':
                reason = 'local_route_unavailable'
            elif occupants is None:
                reason = 'common_occupancy_unknown'
            elif classification == 'touches' or robot['id'] in occupants:
                if occupants - {robot['id']}:
                    reason = 'nonowner_estimated_occupancy'
                elif holder is not None and holder != robot['id']:
                    reason = 'resource_held'
                else:
                    holder = robot['id']
                    outcome = 'would_acquire'
            if reason is not None:
                admitted, outcome = WAIT, 'would_wait'
            events.append(dict(kind='exp03_exploration_shadow_dispatch', resource=RESOURCE, frame=FRAME,
                               decision_id=intent.decision_id, map_version=intent.map_version, robot=robot['id'],
                               intent_index=choice, dispatch_choice=admitted, result=outcome or 'would_dispatch_clear',
                               target=observation['candidates'][choice]['position'], pose_stamp_g=robot.get('pose_stamp'),
                               reason=reason, holder=holder, occupied_by=sorted(occupants) if occupants is not None else None,
                               route_source='F0 projected local grid predecessors' if route else None,
                               route_class=classification, full_local_route=route))
        choices.append(admitted)
        masks.append(tuple(index == admitted and legal for index, legal in enumerate(mask)))

    restricted = frozen(dict(observation, action_mask=masks, valid_counts=[sum(mask) for mask in masks],
                             wait_mask=[robot['state'] == 'idle' and not any(mask)
                                        for robot, mask in zip(observation['robots'], masks, strict=True)]))
    action = JointAction(intent.decision_id, intent.map_version, tuple(choices))
    if any(not slot_mask(restricted, row, action.choices[:row])[choice_to_slot(choice)]
           for row, choice in enumerate(action.choices)):
        raise RuntimeError('Counterfactual dispatch violates the original joint action contract')
    return ShadowDecision(restricted, action, tuple(events))
