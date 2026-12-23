"""Print a balanced future schedule or reanalyse tbw22. Never launch jobs."""
import argparse
from collections import Counter
import csv
from pathlib import Path
import random
from statistics import fmean
import sys

RESULTS = Path(__file__).resolve().parents[2]/'results'
ARMS = ('d0','good','poor','weak')
LIMIT = 120
VALID = ('reached','not_reached_within_budget')


def rows(path):
    with (RESULTS/path).open() as stream:
        return list(csv.DictReader(stream))


def schedule():
    rng = random.Random(20261223)
    seeds = {r['block']:r['physics_seed'] for r in rows('tb-final/pairs.csv')}
    # Keep the radio study's original w/x seeds (including failed x3).
    seeds.update({r['block']:r['physics_seed'] for r in rows('tb-wifi/attempts.csv') if r['arm']=='d0'})
    primary,repeat = [],[]
    for layout in 'wxob':
        arms = rng.sample(ARMS,4)
        blocks = rng.sample([layout+str(n) for n in range(1,5)],4)
        # Williams square balances both position and immediate predecessor.
        for shift,block in enumerate(blocks):
            primary.append((block,[arms[(k+shift)%4] for k in (0,1,3,2)]))
        repeat.append((blocks[0],rng.sample(['d0','good'],2)))
    i = 0
    for cohort,groups in [('primary',primary),('repeat',repeat)]:
        rng.shuffle(groups)
        for block,arms in groups:
            for arm in arms:
                i += 1
                yield dict(position=i,cohort=cohort,block=block,arm=arm,case=block+'f1a2',
                           physics_seed=int(seeds[block]),session=2026325000+i,task=f'tbb23{i:02d}',
                           module='tools.tb_stable' if arm=='d0' else 'tools.tb_wifi',
                           period_s=5,build='tbd2001')


def restricted(r):
    # Integral of the survival indicator to 120 s under administrative censoring.
    # Never write a duration into a missing T98 observation.
    if r['outcome']=='reached' and 0<=float(r['T98_s'])<=LIMIT:
        return float(r['T98_s'])
    if (r['outcome']=='not_reached_within_budget' and not r['T98_s']
            and float(r['window_s'])>=LIMIT):
        return LIMIT
    raise ValueError('Expected an observed hit or a full budget without a hit')


def compare(cohort,slots,arm,control):
    pairs = []
    for (block,key),a in slots.items():
        if key!=arm:
            continue
        b = slots[block,control]
        if any(a[k]!=b[k] for k in ('map','physics_seed','network_seed','native_rng_run')):
            raise ValueError(f'Unmatched {block}')
        pairs.append((a,b))
    valid = [(a,b) for a,b in pairs if a['outcome'] in VALID and b['outcome'] in VALID]
    row = dict(cohort=cohort,arm=arm,control=control,planned=len(pairs),qualified_pairs=len(valid))
    for i,label in enumerate(('arm','control')):
        counts = Counter(p[i]['outcome'] for p in pairs)
        for outcome in ('engineering_error','missing_data','protection'):
            row[label+'_'+outcome] = counts[outcome]
        row[label+'_censored'] = sum(p[i]['outcome']==VALID[1] for p in valid)
        row[label+'_hit_rate'] = round(fmean(p[i]['outcome']=='reached' for p in valid),6) if valid else None
    row['delta_rmst_120_s'] = round(fmean(restricted(a)-restricted(b) for a,b in valid),6) if valid else None
    return row


def historical():
    attempts = rows('tb-wifi/attempts.csv')
    primary = {(r['block'],r['arm']):r for r in attempts if r['phase']!='supplemental'}
    selected = {(r['block'],r['arm']):r for r in attempts if r['used_with_supplement']=='True'}
    for cohort,slots in [('original',primary),('with_supplement',primary|selected)]:
        for arm in ARMS[1:]:
            for control in (['d0'] if arm=='good' else ['d0','good']):
                yield compare(cohort,slots,arm,control)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('schedule','historical'))
    records = list(schedule() if parser.parse_args().action=='schedule' else historical())
    writer = csv.DictWriter(sys.stdout,fieldnames=records[0],lineterminator='\n')
    writer.writeheader()
    writer.writerows(records)
