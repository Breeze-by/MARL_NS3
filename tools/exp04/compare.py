"""Compare all EXP-04 arms on identical receipts. Run via net01/ros-python.sh.

Cell IDs are row * width + column in this decision's received central map.
Area and cost sums are per-decision predictions, not trajectory measurements.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
from time import perf_counter, process_time

from . import replay
from .adapter import install_allocator


def _arm(snapshot, variant):
    allocator = snapshot.allocator()
    install_allocator(type(allocator), variant)
    events = []
    allocator.emit = events.append
    start, cpu = perf_counter(), process_time()
    observation = replay.observe(allocator)
    observed = perf_counter()
    action, utility, count = replay.select_joint(observation)
    elapsed, cpu_ms = (perf_counter() - start)*1000, (process_time() - cpu)*1000
    # Check the live JSON contract without timing disk output as L5 work.
    json.dumps(events, allow_nan=False)
    if variant == 'F0':
        replay.verify(snapshot, allocator=allocator, observation=observation)
    return allocator.exp04_audit, observation, dict(
        variant=variant, choices=action.choices, utility=utility, legal_joints=count,
        conflicts=observation['candidate_conflicts'], valid_counts=observation['valid_counts'],
        observe_ms=(observed-start)*1000, total_ms=elapsed, cpu_ms=cpu_ms)


def _measure(audit, obs, row, baseline):
    resolution = audit.resolution
    ox, oy = obs['map']['origin']
    width = audit.grid.shape[1]

    def cell(position):
        x, y = position
        return math.floor((y-oy)/resolution), math.floor((x-ox)/resolution)

    def ids(cells):
        return sorted(r*width+c for r, c in cells)

    robots = {}
    totals = Counter()
    before, after, selected = set(), set(), set()
    for robot, choice, valid in zip(obs['robots'], row['choices'], obs['valid_counts']):
        name = robot['id']
        stats = audit.robots[name].copy()
        reached = audit.reachable[name]
        original = baseline.reachable[name]
        stats.update(reachable_cells=len(reached), common_f0_cells=len(reached & original),
                     missed_f0_cells=len(original - reached), extra_cells=len(reached - original))
        ranked = audit.raw[name]
        ranks = {id(c): i+1 for i, c in enumerate(ranked)}
        kept = {c['group_id'] for c in ranked[:5]}
        points = []
        for candidate in audit.generated[name]:
            rank = ranks.get(id(candidate))
            p = cell(candidate['position'])
            audit.gain(p)
            hits = audit.visible[p]
            stage = 'dedup'
            if rank is not None:
                before.update(hits)
                if rank > 5:
                    stage = 'cap'
                else:
                    after.update(hits)
                    stage = 'slot' if candidate['valid'] else 'veto'
                    if candidate['index'] == choice:
                        stage = 'selected'
                        selected.update(hits)
                        totals['selected'] += 1
                        totals['selected_approach'] += int(candidate['kind'] == 'approach')
                        totals['path_m'] += candidate['path_cost_estimate_m']
                        totals['remaining_m'] += candidate['remaining_shared_path_m']
                        totals['individual_hits'] += len(hits)
            points.append(dict(group=candidate['group_id'], rank=rank, stage=stage,
                same_group_kept=candidate['group_id'] in kept, kind=candidate['kind'],
                position=candidate['position'], frontier=candidate['shared_frontier_position'],
                path_m=candidate['path_cost_estimate_m'], remaining_m=candidate['remaining_shared_path_m'],
                area_proxy_m2=candidate['information_gain_proxy_m2'], visible_cells=ids(hits)))
        idle = robot['state'] == 'idle'
        stats.update(idle=int(idle), idle_empty=int(idle and not valid), available=valid)
        totals.update(stats)
        robots[name] = dict(state=robot['state'], stages=stats, points=points)
    totals.update(pre_cap_hits=len(before), post_cap_hits=len(after), lost_at_cap_hits=len(before-after),
                  team_hits=len(selected), predicted_m2=len(selected)*resolution**2,
                  snapshots=1, no_assignment=int(not selected and all(c < 0 for c in row['choices'])),
                  idle_without_assignment=int(totals['idle'] > 0 and totals['selected'] == 0))
    for key in ('observe_ms', 'total_ms', 'cpu_ms'):
        totals[key] = row[key]
    row.update(robots=robots, totals=totals, team_visible=ids(selected),
               targets=[obs['candidates'][c]['position'] if c >= 0 else c for c in row['choices']])
    return row


def compare(snapshot):
    arms = [_arm(snapshot, variant) for variant in ('F0', 'F1', 'F2')]
    f0, obs, _ = arms[0]
    if arms[1][0].groups != arms[2][0].groups:
        raise ValueError('F1 and F2 used different WFD clusters')
    rows = [_measure(*arm, f0) for arm in arms]
    for row in rows:
        for other in rows[:2]:
            row['totals']['changed_vs_'+other['variant']] = int(row['targets'] != other['targets'])
    dispatch, = snapshot.events['rl_joint_action']
    return dict(case=snapshot.case.name, decision_id=obs['decision_id'], sim=obs['sim_stamp'],
                map_version=obs['map_version'], shape=f0.grid.shape, origin=obs['map']['origin'],
                resolution=f0.resolution, shared=snapshot.shared, f0_exact=True,
                historical_dispatch=dispatch.get('dispatch_choices'), arms=rows)


def run(case, output):
    totals = {variant: Counter() for variant in ('F0', 'F1', 'F2')}
    with (output / (case.name + '.jsonl')).open('x') as stream:
        for snapshot in replay.iter_snapshots(case):
            decision = compare(snapshot)
            for arm in decision['arms']:
                totals[arm['variant']].update(arm['totals'])
            print(json.dumps(decision, allow_nan=False, separators=(',', ':')), file=stream, flush=True)
    with (output / (case.name + '.json')).open('x') as stream:
        json.dump(dict(case=str(case), totals=totals), stream, allow_nan=False, indent=2)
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
