#!/usr/bin/env python3
"""Request the EXP-02 S02 passing-bay route through the C1 resource gate."""

import argparse
import json
from pathlib import Path


def build(workorder):
    goals = workorder['goals']
    expected = [('tb1', 25), ('tb2', 25), ('tb3', 25), ('tb2', 40), ('tb1', 55),
                ('tb1', 75), ('tb2', 95), ('tb2', 110), ('tb2', 125)]
    if [(row['robot'], row['release_g']) for row in goals] != expected:
        raise ValueError('Expected the EXP-02 nine-goal S02-v4 staged workorder')
    if any(row.get('goal_id', str(index)) != str(index) for index, row in enumerate(goals, 1)):
        raise ValueError('Expected default goal IDs from the S02-v4 staged workorder')

    bounds, = (row['bounds'] for row in workorder['resources'] if row['id'] == 'counterflow')
    for row, release in zip(goals[6:], (75, 95, 110)):
        row['release_g'] = release
    workorder['source_scenario_id'] = workorder['scenario_id']
    workorder['scenario_id'] = 'S02-exp03-c1-passing-bay'
    workorder['exp03_release_changes'] = {'7': [95, 75], '8': [110, 95], '9': [125, 110]}
    workorder['resource_leasing'] = dict(version='exp03-resource-lease-v1', frame='merge_map',
        resources={'counterflow': dict(bounds=bounds, goal_chains=[['2', '4'], ['5', '6'], ['7', '8', '9']])})
    return workorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    workorder = build(json.loads(args.source.read_text()))
    with args.output.open('x') as stream:
        json.dump(workorder, stream, indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
