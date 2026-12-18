#!/usr/bin/env python3
"""Reserve the S01/S07 intersection in the discrete C1 fixture graph."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.exp03.planning import cooperative_astar


def build(workorder, variant='C1'):
    goals = workorder['goals']
    bounds, = (row['bounds'] for row in workorder['resources'] if row['id'] == 'intersection')
    crossing = {row['robot']: row.get('goal_id', str(index))
                for index, row in enumerate(goals, 1) if row['release_g'] >= 55}
    if list(crossing) != ['tb1', 'tb2'] or len(goals) != 5:
        raise ValueError('Expected the five-target EXP-02 S01 or S07 workorder')

    graph = {'west': ['intersection'], 'south': ['intersection'],
             'intersection': ['east', 'north'], 'east': [], 'north': []}
    tasks = {crossing['tb1']: ('west', 'east'), crossing['tb2']: ('south', 'north')}
    if variant == 'C1':
        algorithm, success = 'fixed-priority-cooperative-astar', 'solved'
        limits = dict(priority=list(tasks), horizon=8, max_expansions=100)
        plan = cooperative_astar(graph, tasks, **limits)
    else:
        from tools.exp03.cbs import conflict_based_search
        algorithm, success = 'conflict-based-search', 'optimal_within_horizon'
        limits = dict(horizon=8, max_high_level_expansions=100, max_low_level_expansions=1000)
        plan = conflict_based_search(graph, tasks, **limits)
    if plan.reason != success:
        raise RuntimeError(f'{variant} intersection plan failed: {plan.reason}')
    queue = sorted(plan.paths, key=lambda goal_id: plan.paths[goal_id].index('intersection'))
    workorder['exp03_discrete_plan'] = dict(algorithm=algorithm, graph=graph, tasks=tasks,
                                          limits=limits, **asdict(plan))
    workorder['resource_leasing'] = dict(version='exp03-resource-lease-v1', frame='merge_map',
                                        resources={'intersection': dict(bounds=bounds, goal_ids=queue)})
    return workorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--variant', choices=('C1', 'C2'), default='C1')
    args = parser.parse_args()
    workorder = build(json.loads(args.source.read_text()), args.variant)
    with args.output.open('x') as stream:
        json.dump(workorder, stream, indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
