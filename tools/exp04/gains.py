"""Offline team map changes between real, adjacent PolicyTrace decisions."""

import argparse
from collections import Counter
from itertools import pairwise
import json
from pathlib import Path
import sys

import numpy as np


REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / 'workspace/gz01'), str(REPO / 'workspace/src/multi_robot_exploration')]
from metrics import load_reference, measure, sample_received


def read_actions(case):
    decisions, actions = [], {}
    with (case / 'controller/allocation-events.jsonl').open() as stream:
        for line in stream:
            if not line.startswith(('{"kind": "traditional_real_decision"', '{"kind": "rl_actual_nav2_goal_')):
                continue
            row = json.loads(line)
            kind = row['kind']
            if kind == 'traditional_real_decision':
                observation = row['observed_state_and_candidates']
                decisions.append(dict(sequence=row['sequence'], decision_id=row['decision_id'],
                                      g=observation['sim_stamp'], map_g=observation['map']['stamp'],
                                      map_version=observation['map_version'], trace=Path(row['input_npz']).name))
                continue
            uuid = row['request_uuid']
            if kind.endswith('_request'):
                actions[uuid] = dict(robot=row['robot'], token=row['token'], decision_id=row['decision_id'],
                                     goal=row['merge_map_target'], request_g=row['sim'])
            elif kind.endswith('_response'):
                actions[uuid].update(response_g=row['sim'], accepted=row['accepted'])
            elif kind.endswith('_result'):
                actions[uuid].update(terminal_g=row['sim'], raw_status=row['raw_status'])
    return decisions, actions


def measured_maps(case, decisions, reference):
    for decision in decisions:
        path = case / 'controller/policy-trace' / decision['trace']
        if not path.is_file():
            yield dict(decision, invalid='missing_trace'), None
            continue
        with np.load(path) as trace:
            sampled = sample_received(trace['received_shared_cells'], float(trace['received_resolution']),
                                      (*trace['received_origin'], 0.), reference)
        metrics = measure(sampled, reference)
        point = dict(decision, coverage=metrics['coverage'], valid=metrics['map_quality_valid'])
        if not point['valid']:
            point['invalid'] = metrics['map_quality_warnings'] or [metrics['alignment_assessment']]
        yield point, (sampled == 0) & reference.reference_free


def analyze(case):
    scene = json.loads((case.parent / 'scenes' / f'{case.name}.json').read_text())
    positions = [(r['x'], r['y']) for r in scene['robots']]
    reference, _ = load_reference(REPO / scene['world_relative_phase'], REPO / 'assets/gazebo_models', positions)
    decisions, actions = read_actions(case)
    windows = []
    for (a, before), (b, after) in pairwise(measured_maps(case, decisions, reference)):
        start, end = a['g'], b['g']
        window = dict(start=a, end=b,
                      requested=[u for u, r in actions.items() if start <= r['request_g'] < end],
                      active=[u for u, r in actions.items() if r.get('accepted') and r['response_g'] < end
                              and r.get('terminal_g', float('inf')) > start],
                      terminals=[u for u, r in actions.items() if start <= r.get('terminal_g', -1) < end])
        if b['sequence'] != a['sequence']+1 or round(end * 1e9)-round(start * 1e9) != 5_000_000_000:
            window['status'] = 'non_adjacent'
        elif before is None or after is None:
            window['status'] = 'missing_trace'
        elif not (a['valid'] and b['valid']):
            window['status'] = 'invalid_endpoint'
        else:
            window.update(status='valid', added_cells=int((after & ~before).sum()),
                          lost_cells=int((before & ~after).sum()))
            for key in ('added', 'lost'):
                window[key + '_m2'] = round(window[key + '_cells'] * reference.resolution**2, 6)
        windows.append(window)
    valid = [row for row in windows if row['status'] == 'valid']
    totals = {key: round(sum(row[key] for row in valid), 6) if valid else None
              for key in ('added_m2', 'lost_m2')}
    return dict(case=str(case), world=scene['world_relative_phase'], resolution_m=reference.resolution,
                reference_cells=int(reference.reference_free.sum()),
                scope='Observed team PolicyTrace maps, adjacent 5 s snapshots only. Actions use [start,end). '
                      'Repeated changes count each time. No per-robot or counterfactual attribution.',
                summary=dict(decisions=len(decisions), windows=len(windows), valid=len(valid),
                             status_counts=Counter(w['status'] for w in windows), **totals),
                actions=actions, windows=windows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for case in args.cases:
        report = analyze(case)
        with (args.output / f'{case.name}.json').open('x') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
        print(case.name, json.dumps(report['summary']))
