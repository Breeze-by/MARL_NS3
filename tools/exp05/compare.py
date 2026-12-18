"""Replay F0+C0 receipts and compare L6 intentions with admitted choices.

Run via net01/ros-python.sh. Each decision starts from historical state.
Paths, remaining shared routes and A0 utility are predictions. Only the
historical dispatch column is sourced from the original execution.
"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from multi_robot_exploration.allocation import KEEP, WAIT
from multi_robot_exploration.joint import _base_slot_mask, slot_mask, slot_to_choice
from room_coordination import plain_selector
from tools.exp04 import replay
from . import assignment


VARIANTS = ('A0', 'A1', 'A2', 'A3')


def _legal(mask):
    return tuple(slot_to_choice(i) for i in np.flatnonzero(mask))


def _baseline(obs):
    start = perf_counter()
    action, utility, count = plain_selector.select_joint(obs)
    elapsed = (perf_counter() - start) * 1000
    # A0 enumerates legal joints directly. It has no independent raw stage.
    rows = [dict(robot=robot['id'], raw=c, choice=c, changed=False,
                 reason='keep' if c == KEEP else 'wait' if c == WAIT else 'accepted')
            for robot, c in zip(obs['robots'], action.choices)]
    return action, dict(variant='A0', choices=action.choices, raw_choices=action.choices,
                        rows=rows, raw_conflicts=[], retries=[], solver=dict(
                            utility_m2_per_sim_s=utility, legal_joint_assignments=count),
                        joint_ms=elapsed)


def _costs(slots, choice, prefix=''):
    point = slots[choice] if choice >= 0 else None
    return {prefix+'selected': int(point is not None),
            prefix+'wait': int(choice == WAIT),
            prefix+'approach': int(point is not None and point['kind'] == 'approach'),
            prefix+'path_m': point['path_cost_estimate_m'] if point else 0.,
            prefix+'remaining_m': point['remaining_shared_path_m'] if point else 0.}


def _measure(obs, action, audit, baseline, base):
    choices = action.choices
    if (action.decision_id != obs['decision_id'] or action.map_version != obs['map_version']
            or len(choices) != len(obs['robots']) or choices != audit['choices']):
        raise ValueError('Mismatched action and decision')
    totals = Counter(snapshots=1, changed_vs_a0=int(choices != baseline),
                     raw_changed_vs_a0=int(audit['raw_choices'] != baseline),
                     raw_conflict_pairs=len(audit['raw_conflicts']),
                     raw_conflict_snapshots=int(bool(audit['raw_conflicts'])),
                     retries=len(audit['retries']),
                     a0_utility_m2_per_sim_s=plain_selector.joint_utility(obs, choices))
    for conflict in audit['raw_conflicts']:
        totals['raw_conflict_' + conflict['reason']] += 1
    for key in ('raw_ms', 'admission_ms', 'joint_ms'):
        if key in audit:
            totals[key] = audit[key]
    if audit['variant'] == 'A2':
        # Retried scores use the fixed prefix. Do not fold them into raw utility.
        for prefix, solver in [('', audit['solver'])] + [('retry_', r['solver']) for r in audit['retries']]:
            for key in ('rays', 'blocked_rays', 'unknown_cells', 'unknown_rays'):
                totals[prefix+key] += solver[key]
            for step in solver['rounds']:
                totals[prefix+'utility'] += step['utility']
                totals[prefix+'score'] += step['score']
                totals[prefix+'negative_utility'] += int(step['utility'] < 0.)

    for i, choice in enumerate(choices):
        row = audit['rows'][i]
        legal = _legal(slot_mask(obs, i, choices[:i]))
        if choice not in legal or row['choice'] != choice or row.get('legal', legal) != legal:
            raise ValueError((obs['decision_id'], audit['variant'], i, 'illegal C0 choice'))
        raw = row['raw']
        available = sum(c >= 0 for c in base[i])
        stats = dict(available=available, eligible=int(available > 0),
                     keep=int(choice == KEEP), empty=int(base[i] == (WAIT,)),
                     conflict_wait=int(available > 0 and choice == WAIT),
                     changed=int(row['changed']), replacement=int(raw >= 0 and raw != choice and choice >= 0),
                     to_wait=int(raw >= 0 and choice == WAIT), from_wait=int(raw == WAIT and choice >= 0),
                     rows_vs_a0=int(choice != baseline[i]), raw_rows_vs_a0=int(raw != baseline[i]))
        stats.update(_costs(obs['candidates'], raw, 'raw_'))
        stats.update(_costs(obs['candidates'], choice))
        stats['reason_'+row['reason']] = 1
        row.update(legal=legal, totals=stats)
        totals.update(stats)
    totals['changed_snapshots'] = int(totals['changed'] > 0)
    totals['no_assignment'] = int(totals['selected'] == 0)
    audit['totals'] = totals
    return audit


def compare(snapshot):
    allocator = snapshot.allocator()
    obs = replay.observe(allocator)
    verified = replay.verify(snapshot, allocator=allocator, observation=obs)
    action, audit = _baseline(obs)
    if action.choices != verified['choices']:
        raise ValueError('Replay and timed A0 choices differ')
    base = [_legal(_base_slot_mask(obs, i)) for i in range(len(obs['robots']))]
    arms = [_measure(obs, action, audit, action.choices, base)]
    for variant in VARIANTS[1:]:
        choice, audit = assignment.select_joint(obs, variant)
        arms.append(_measure(obs, choice, audit, action.choices, base))

    keys = ('index', 'robot', 'valid', 'kind', 'position', 'shared_frontier_position',
            'path_cost_estimate_m', 'remaining_shared_path_m', 'information_gain_proxy_m2')
    return dict(case=snapshot.case.name, sim=verified['sim'], decision_id=verified['decision_id'],
                map_version=obs['map_version'], shared=verified['shared'], f0_exact=verified['exact'],
                robots=[dict(robot=r['id'], state=r['state'], target=r['target'], base_legal=b)
                        for r, b in zip(obs['robots'], base)],
                slots=[{k: c[k] for k in keys} for c in obs['candidates']],
                candidate_conflicts=obs['candidate_conflicts'], valid_counts=obs['valid_counts'],
                goal_separation_m=obs['goal_separation_m'], origin=obs['map']['origin'],
                resolution=obs['map']['resolution'], arms=arms,
                historical_dispatch=verified['historical_dispatch_choices'])


def run(case, output):
    totals = {v: Counter() for v in VARIANTS}
    robots = {v: defaultdict(Counter) for v in VARIANTS}
    with (output / (case.name + '.jsonl')).open('x') as stream:
        for snapshot in replay.iter_snapshots(case):
            decision = compare(snapshot)
            for arm in decision['arms']:
                totals[arm['variant']].update(arm['totals'])
                for row in arm['rows']:
                    robots[arm['variant']][row['robot']].update(row['totals'])
            print(json.dumps(decision, allow_nan=False, separators=(',', ':')), file=stream, flush=True)
    with (output / (case.name + '.json')).open('x') as stream:
        json.dump(dict(case=str(case), totals=totals, robots=robots), stream, allow_nan=False, indent=2)
        stream.write('\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=1)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [pool.submit(run, case, args.output) for case in args.cases]
        for job in jobs:
            job.result()


if __name__ == '__main__':
    main()
