"""ROSOrin Wi-Fi comparison: python3 -B -m study.radio run [first [last]]."""
import csv
import json
import sys
from . import paired

FIXED = '--fixed' in sys.argv
OUT = paired.WS/'study'/('radio30-fixed' if FIXED else 'radio30')


def attempts():
    """Keep the original 12 rows intact, then append independently named repeats."""
    with (OUT/'schedule.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    primary = {row['task']:row for row in rows}
    for line in (OUT/'events.jsonl').read_text().splitlines():
        event = json.loads(line)
        if event['state']=='RUN' and 'retry_of' in event:
            source = primary[event['retry_of']]
            if any(source[k]!=str(event[k]) for k in ('case','platform','arm','seed')):
                raise ValueError('Retest differs from the original block')
            rows.append(dict(source,task=event['task'],session=str(event['session']),retry_of=event['retry_of']))
    return rows


def schedule():
    rows = []
    arms = ('good', 'load:240')
    for i in range(2):
        for key, seeds in paired.SEEDS.items():
            for arm in arms:
                n = len(rows)+1
                prefix, start = ('tbrx31',2026396000) if FIXED else ('tbrd30',2026395000)
                rows.append(dict(task=f'{prefix}{n:02}', case=f'{key}{i+1}f1a2',
                                 seed=seeds[i], session=start+n, platform='ROSOrin', arm=arm))
            arms = arms[::-1]
    return rows


if __name__ == '__main__':
    if FIXED:
        sys.argv.remove('--fixed')
    paired.schedule = schedule
    paired.OUT = OUT
    paired.main()
