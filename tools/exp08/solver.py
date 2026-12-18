"""Real CA*/CBS on a directed contraction of a measured conflict corridor."""
from time import perf_counter

from tools.exp03.cbs import conflict_based_search
from tools.exp03.planning import cooperative_astar
from .explore_config import BUDGET


def solve(variant, participants, budget=BUDGET):
    """Contract each verified private approach and exit to one directed edge.

    Crossing the common node is mandatory, and an active committed approach
    owns that node from step zero. The discrete paths order access only.
    The physical owner holds through terminal and verified footprint clearance.
    """
    priority = sorted(participants)
    committed = [robot for robot in priority if participants[robot]['committed']]
    if len(committed) > 1:
        raise ValueError('Cannot reassign overlapping active commitments')
    passage = 'shared'
    graph = {passage: []}
    tasks = {}
    for robot in priority:
        start, end = robot + '/wait', robot + '/exit'
        if robot in committed:
            start = passage
        else:
            graph[start] = [passage]
        graph[passage].append(end)
        graph[end] = []
        tasks[robot] = (start, end)
    before = perf_counter()
    if variant == 'C1':
        result = cooperative_astar(graph, tasks, priority=priority,
                                   horizon=budget['horizon'], max_expansions=budget['c1_expansions'])
        expanded = dict(total=result.expansions, failed_agent=result.failed_agent)
    elif variant == 'C2':
        result = conflict_based_search(graph, tasks, horizon=budget['horizon'],
                                       max_high_level_expansions=budget['c2_high'],
                                       max_low_level_expansions=budget['c2_low'])
        expanded = dict(high=result.high_level_expansions, low=result.low_level_expansions,
                        limit=result.budget_level)
    else:
        raise ValueError('Expected C1 or C2')
    elapsed = perf_counter() - before
    reason = 'wall_timeout' if elapsed > budget['wall_s'] else result.reason
    order, cost = [], None
    if reason in ('solved', 'optimal_within_horizon'):
        visits = {robot: result.paths[robot].index(passage) for robot in tasks}
        order = sorted(tasks, key=visits.get)
        if len(set(visits.values())) != len(order) or committed != order[:len(committed)]:
            raise ValueError('Discrete path cannot be executed under the committed owner')
        cost = sum(len(path) - 1 for path in result.paths.values())
    return dict(graph=graph, tasks=tasks, priority=priority, committed=committed,
                paths=result.paths, order=order, reason=reason, expanded=expanded,
                sum_of_costs=cost, elapsed_wall_s=elapsed, budget=budget, variant=variant)
