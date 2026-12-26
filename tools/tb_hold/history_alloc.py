"""Reconstruct allocation differences from the two guarded Waffle v3 studies.

Run /usr/bin/python3 -B -m tools.tb_hold.history_alloc from the project root.
D0 is a local TCP gateway without extra hold. Jitter and loss comparisons use
a fixed 0.30 s reference with no omissions. Each qualified pair appears once.
Filter original=True for primary results, or use all rows for the sensitivity
analysis including accepted supplements. The source attempts.csv files retain
every failure and both main and supplemental task IDs.
"""
from statistics import fmean

from tools.tb_wifi.design import VALID, restricted, rows
from .allocation import RESULTS, RUNS, analyze, read, summary, write


STUDIES = (
    ('tbre21', 'tb-comm-stable', 'd0', ('d1', 'd2', 'd3', 'd4', 'd5')),
    ('tbre21', 'tb-comm-stable', 'd3', ('j1', 'j2', 'l1', 'l2')),
    ('tbw22', 'tb-wifi', 'd0', ('good', 'poor', 'weak')),
)


def settings(row):
    ready = read(RUNS/row['task']/'ready'/f"{row['case']}.json")
    radio = ready.get('tb_wifi')
    arm = radio['mode'] if radio else ready['tb_comm']['arm']
    if (row['outcome'] not in VALID or row['comm_state']!='VERIFIED'
            or arm!=row['arm'] or ready['tb_t98']['decision_period_s']!=5
            or ready.get('tb_hold') or ready['fixed_seeds']['physics_seed']!=int(row['physics_seed'])
            or radio and (radio['seed']!=int(row['physics_seed']) or radio['offset_ns']!=2_000_000_000)):
        raise ValueError(f"Unexpected historical order {row['task']}")
    return tuple(ready[k] for k in ('map','world_sha256','common_start_xy_yaw','fixed_seeds',
                                    'exp05_maps','behavior_contract','tb_stable'))


def compare(base,trial):
    if base['case']!=trial['case'] or settings(base)!=settings(trial):
        raise ValueError(f"Unmatched orders {base['task']} and {trial['task']}")
    # The Wi-Fi path differs from D0 throughout startup. Only manual waits
    # and omissions start at G20. Do not label pre-autonomy traffic as D0.
    start = 0. if trial['arm'] in ('good','poor','weak') else 20.
    pair,slots,robots = analyze(trial['arm'],trial['block'],base['task'],trial['task'],base['case'],start)
    for side,row in [('control',base),('treatment',trial)]:
        pair[side+'_main_task'] = row['main_task']
        pair[side+'_outcome'] = row['outcome']
        pair[side+'_T98_s'] = row['T98_s']
        pair[side+'_restricted_s'] = restricted(row)
    pair['delta_restricted_s'] = restricted(trial)-restricted(base)
    return pair,slots,robots


def main():
    pairs,slots,robots,summaries = [],[],[],[]
    for batch,source,reference,arms in STUDIES:
        attempts = rows(source+'/attempts.csv')
        selected = {(r['block'],r['arm']):r for r in attempts if r['used_with_supplement']=='True'}
        blocks = [r['block'] for r in attempts if r['arm']==reference and r['phase']!='supplemental']
        for arm in arms:
            group = []
            for block in blocks:
                base,trial = selected.get((block,reference)),selected.get((block,arm))
                if not base or not trial:
                    continue
                meta = dict(batch=batch, reference_arm=reference,
                            original=all(r['phase']!='supplemental' for r in (base,trial)),
                            with_supplement=True)
                pair,ticks,cars = compare(base,trial)
                group.append(dict(pair,**meta))
                slots.extend(dict(row,**meta) for row in ticks)
                robots.extend(dict(row,**meta) for row in cars)
            pairs.extend(group)
            for cohort,data in [('original',[p for p in group if p['original']]),('with_supplement',group)]:
                summaries.append(dict(summary(arm,data),batch=batch,cohort=cohort,
                                      reference_arm=reference,planned=len(blocks),
                                      delta_rmst_120_s=fmean(p['delta_restricted_s'] for p in data)
                                      if data else None))
    output = RESULTS/'tb-allocation'
    output.mkdir(exist_ok=True)
    for title,data in [('pairs',pairs),('slots',slots),('robots',robots),('summary',summaries)]:
        write(output/f'history-{title}.csv',data)


if __name__=='__main__':
    main()
