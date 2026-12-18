"""Independent, post-exit entrance and passage checks on the EXP-06 b layout."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.exp02 import analyze
from tools.tb_compare.audit import check_exit
from tools.tb_compare.batch import active_slot, lines, read
from tools.tb_compare.report import save

ROBOTS = ('tb1', 'tb2', 'tb3')
WEST, EAST, HALF = -1.6, 2.9, .45


def events(poses, corners):
    """Same G-axis model centres and rotated main-box bounds as EXP-06."""
    t = np.array(sorted(poses))
    samples = np.array([poses[g] for g in t])
    x,y,_ = samples.T
    box = analyze.poly_batch(samples, np.asarray(corners))
    xmin,ymin = box.min(axis=1).T
    xmax,ymax = box.max(axis=1).T

    def first(mask):
        return float(t[mask][0]) if mask.any() else None

    center = (WEST <= x) & (x <= EAST) & (abs(y) <= HALF)
    edge = (xmax >= WEST) & (xmin <= EAST) & (ymin <= HALF) & (ymax >= -HALF)
    inside = (xmin >= WEST) & (xmax <= EAST) & (ymin >= -HALF) & (ymax <= HALF)
    bay = (-.25 <= x) & (x <= 1.55) & (HALF < y) & (y <= 2.25)
    # The registered initial positions are entirely in the west or east room.
    # Reaching the side bay or backing out through the same end cannot qualify.
    opposite = xmin > EAST if xmax[0] < WEST else xmax < WEST
    crossed = np.maximum.accumulate(inside) & opposite
    clear_bay = (xmin >= -.25) & (xmax <= 1.55) & (ymin > HALF) & (ymax <= 2.25)
    return dict(edge=first(edge), center=first(center), inside=first(inside),
                through=first(crossed), bay_center=first(bay), bay_clear=first(clear_bay))


def observed(path):
    # trajectories.csv lacks heading. Decode only the independent pose rows.
    with path.open('rb') as stream:
        for line in stream:
            if line.startswith(b'{"kind":"model_states"'):
                row = json.loads(line)
                if row['clock_sim_ns'] is not None:
                    yield dict(g=row['clock_sim_ns']/analyze.NANO, models=row['models'])


def window(task, name):
    check_exit(task/name)
    audit = read(task/'audit'/f'{name}.json')
    summary = read(task/f'analysis-{name}'/'summary.json')
    if (audit['case'] != name or audit['reference'] != 'b'
            or audit['world'] != 'inputs/worlds/exploration-exp06/b.sdf'):
        raise ValueError(f'{name}: expected the original single-lane layout')
    t95 = audit['coverage']['T95_s']
    cut = None if t95 is None else round(20+t95, 9)
    result = dict(T95_s=t95, T95_g=cut, pose_qualified=False)
    if not (audit['full_window'] and summary['qualification']['observer_closed']
            and summary['qualification']['paired_model_coverage']):
        return result
    poses,_ = analyze.model_samples(observed(task/'observe'/f'{name}.jsonl'),20,140,ROBOTS)
    gap = summary['analysis_parameters']['model_gap']
    spans = [analyze.span(list(p),20,140,gap) for p in poses.values()]
    if any(span['missing_intervals_g'] for span in spans):
        return result
    result.update(pose_qualified=True, max_gap_s=max(s['max_gap_sim_s'] for s in spans))
    by_robot = {n:events(p,summary['body_footprint_corners_m']) for n,p in poses.items()}
    for event in ('edge','center','inside','through','bay_center','bay_clear'):
        times = {n:row[event] for n,row in by_robot.items()}
        earliest = min((t for t in times.values() if t is not None), default=None)
        result[event+'_by_T95'] = None if cut is None else earliest is not None and earliest <= cut
        result[event+'_full'] = earliest is not None
        result[event+'_first_g'] = earliest
        result.update({n+'_'+event+'_g':g for n,g in times.items()})
    return result


def report(task, output):
    progress = {r['identity']:r for r in lines(task/'progress.jsonl')}
    rows = []
    for slot in read(task/'plan.json')['slots']:
        if slot['reference'] != 'b':
            continue
        slot = active_slot(task,slot)
        name = slot['identity']
        state = progress[name]['state']
        row = dict(identity=name,block=slot['block'],physics_seed=slot['physics_seed'],
                   arm=slot['frontier_variant']+slot['assignment_variant'],state=state)
        if state == 'AUDITED':
            row.update(window(task,name))
        rows.append(row)
    save(output,rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',default='tbfinal16')
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report(Path('local-runs')/args.task,args.output)
