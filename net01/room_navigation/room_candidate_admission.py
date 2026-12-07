"""Room V4 route admission and frontier redundancy rules."""

import inspect
import math
import os
import textwrap


REVISION = 'room-route-admission-v1'
FRONTIER_REVISION = 'room-frontier-redundancy-v1'
CANDIDATE_LIMIT = 5
PEER_GOAL_RADIUS_M = 2.0
MAX_PATH_RATIO = 2 / 3
MIN_AREA_RATIO = 1.5


def select_route_safe_candidates(allocator, robot, ranked, admit, route_for):
    """Fill vetoed places from the existing ranked pool under the same route test."""
    admitted, rejected, replacements = [], [], []
    checked = 0
    for candidate in ranked[:CANDIDATE_LIMIT]:
        checked += 1
        if admit(candidate, route_for(candidate)):
            admitted.append(candidate)
        else:
            candidate['valid'] = candidate['traditional_eligible'] = False
            rejected.append(candidate)

    if not rejected:
        return admitted

    original_valid_count = len(admitted)
    for candidate in ranked[CANDIDATE_LIMIT:]:
        if len(admitted) == CANDIDATE_LIMIT:
            break
        checked += 1
        if admit(candidate, route_for(candidate)):
            admitted.append(candidate)
            replacements.append(candidate)

    allocator.event('room_route_admission_decision', decision_id=allocator.decision_id,
                    robot=robot, original_valid_count=original_valid_count,
                    final_valid_count=len(admitted), candidates_checked=checked,
                    original_rejects=[candidate_identity(row) for row in rejected],
                    replacement_candidates=[candidate_identity(row) for row in replacements])
    # Preserve the baseline's invalid slots if the rest of the ranked pool
    # cannot fill them. Preserve baseline group order for all retained slots.
    unfilled = CANDIDATE_LIMIT - len(admitted)
    return sorted(admitted + rejected[:unfilled], key=lambda candidate: candidate['index'])


def candidate_identity(candidate):
    return {key: candidate[key] for key in ('group_id', 'position')}


def mask_redundant_frontiers(allocator, robot, candidates):
    """Mask inferior direct frontiers near peers' current owned targets."""
    peers = [peer for peer in allocator.robots.values() if peer.name != robot.name]
    if robot.state != 'idle' or any(peer.state not in ('active', 'pending') or peer.target is None for peer in peers):
        # With multiple idle robots, the alternative could compete with a new
        # goal in the same joint assignment. Restrict this version to one idle.
        return
    direct = [candidate for candidate in candidates if candidate['valid'] and candidate['kind'] == 'frontier']
    peer_targets = {peer.name: peer.target for peer in peers}

    def near_peer_target(candidate):
        return any(math.dist(candidate['position'], target) <= PEER_GOAL_RADIUS_M
                   for target in peer_targets.values())

    away = [candidate for candidate in direct if not near_peer_target(candidate)]
    for candidate in direct:
        if not near_peer_target(candidate):
            continue
        alternative = next((other for other in away
                            if other['path_cost_estimate_m'] <= MAX_PATH_RATIO * candidate['path_cost_estimate_m']
                            and other['information_gain_proxy_m2'] >= MIN_AREA_RATIO * candidate['information_gain_proxy_m2']),
                           None)
        if alternative is None:
            continue
        candidate['valid'] = candidate['traditional_eligible'] = False
        allocator.event('room_frontier_redundancy_decision', revision=FRONTIER_REVISION,
                        decision_id=allocator.decision_id, robot=robot.name,
                        candidate=frontier_identity(candidate), alternative=frontier_identity(alternative),
                        peer_targets=peer_targets, peer_goal_radius_m=PEER_GOAL_RADIUS_M,
                        max_path_ratio=MAX_PATH_RATIO, min_area_ratio=MIN_AREA_RATIO)


def frontier_identity(candidate):
    return {key: candidate[key] for key in ('position', 'group_id', 'path_cost_estimate_m',
                                           'information_gain_proxy_m2')}


def install(allocator_class):
    """Change only the bound method in the trial HQ process."""
    original = allocator_class.get_observation
    source = textwrap.dedent(inspect.getsource(original))
    old_first_line = '    self.decision_id += 1\n'
    new_first_line = '''    if self.decision_id == 0:
        if self.candidate_mode != 'rl04_approach_v2' or self.active_route_guard is None:
            raise RuntimeError('The route-admission trial requires the V4 allocator and route guard')
        self.event('room_route_admission_applied', revision=REVISION,
                   frontier_redundancy_revision=FRONTIER_REVISION, pid=os.getpid())
    self.decision_id += 1
'''
    old_selection = '''            candidates[robot_begin:]=[c for c in raw if c['index'] in selected][:5]
        if local_data is not None and check_active_route:
'''
    new_selection = '''            ranked = [c for c in raw if c['index'] in selected]
            if local_data is not None and check_active_route:
                def route_for(candidate):
                    x, y = candidate['position']
                    target = (math.floor((y - oy) / res), math.floor((x - ox) / res))
                    return grid_route(target, (r, column), local_predecessors, w, res, (ox, oy), robot.pose)
                retained = select_route_safe_candidates(
                    self, robot.name, ranked, active_route_guard, route_for)
                mask_redundant_frontiers(self, robot, retained)
                candidates[robot_begin:] = retained
            else:
                candidates[robot_begin:] = ranked[:5]
        if local_data is not None and check_active_route and not approach_mode:
'''
    for old, new in ((old_first_line, new_first_line), (old_selection, new_selection)):
        if source.count(old) != 1:
            raise ValueError('The source-bound V4 Allocator.get_observation seam changed')
        source = source.replace(old, new, 1)

    scope = dict(original.__globals__, select_route_safe_candidates=select_route_safe_candidates,
                 mask_redundant_frontiers=mask_redundant_frontiers, os=os,
                 REVISION=REVISION, FRONTIER_REVISION=FRONTIER_REVISION)
    exec(compile(source, __file__, 'exec'), scope)
    allocator_class.get_observation = scope['get_observation']
