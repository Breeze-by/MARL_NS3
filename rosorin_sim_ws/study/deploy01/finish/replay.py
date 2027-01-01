"""Evaluate a stop candidate on received decisions only. Never read coverage or reference maps."""
import csv
import json
from collections import deque
from pathlib import Path
import sys

import numpy as np

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT.parents[2]))
from host_paths import REPO
RUNS = REPO / 'local-runs'


def write(name, rows):
    with (OUT/name).open('w', newline='') as f:
        w = csv.DictWriter(f,rows[0],lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def observe(case):
    controller = case/'controller'
    recent = deque(maxlen=6)
    with (controller/'allocation-events.jsonl').open() as events:
        for line in events:
            if line.startswith('{"kind": "exp04_candidates"'):
                report = json.loads(line)
            elif line.startswith('{"kind": "traditional_real_decision"'):
                event = json.loads(line)
                obs = event['observed_state_and_candidates']
                if report['decision_id'] != obs['decision_id'] or report['map_version'] != obs['map_version']:
                    raise ValueError('Unmatched frontier report')
                with np.load(controller/'policy-trace'/Path(event['input_npz']).name) as z:
                    known = int(np.count_nonzero(z['received_shared_cells'] >= 0))
                agents = obs['robots']
                stamp = obs['sim_stamp']
                row = dict(task=case.parent.name,case=case.name,decision=obs['decision_id'],g=stamp,
                           version=obs['map_version'],known=known,age_s=stamp-obs['map']['stamp'],
                           oldest_pose_s=max(stamp-a['pose_stamp'] for a in agents),
                           idle=sum(a['state']=='idle' and not a['action_uuid'] and not a['target'] for a in agents),
                           all_wait=all(c==-2 for c in event['choices']),
                           assignable=sum(obs['valid_counts']),
                           retained=sum(s['retained'] for s in report['stages'].values()),
                           reachable=sum(c['reachable'] and c['valid'] and c['local_map_valid']
                                         for c in obs['candidates']),
                           prior_success=all(a['last_status']=='succeeded' for a in agents))
                recent.append(row)
                row['stable'] = (len(recent)==6 and 4.999999<=stamp-recent[0]['g']<=5.000001
                                 and recent[0]['version']<row['version']
                                 and max(r['known'] for r in recent)-min(r['known'] for r in recent)<=8)
                row['idle_stable'] = row['stable'] and all(
                    r['idle']==3 and r['all_wait'] and 0<=r['age_s']<=2 and 0<=r['oldest_pose_s']<=.4
                    for r in recent)
                row['complete_candidate'] = row['idle_stable'] and row['prior_success'] and all(
                    r['retained']==r['reachable']==0 for r in recent)
                yield row


def main():
    marks, totals = [], []
    # timing.csv is the previously declared cohort. Only task and case names are used.
    with (OUT.parent/'timing.csv').open() as f:
        for run in csv.DictReader(f):
            rows = list(observe(RUNS/run['task']/run['case']))
            marks.extend(rows)
            last = rows[-1]
            totals.append(dict(task=run['task'],case=run['case'],decisions=len(rows),
                               all_idle=sum(r['idle']==3 for r in rows),
                               all_idle_after_first=sum(r['idle']==3 for r in rows[1:]),
                               all_wait=sum(r['all_wait'] for r in rows),
                               no_available_action=sum(r['assignable']==0 for r in rows),
                               no_reachable=sum(r['reachable']==0 for r in rows),
                               no_retained=sum(r['retained']==0 for r in rows),
                               stable=sum(r['stable'] for r in rows),
                               idle_stable=sum(r['idle_stable'] for r in rows),
                               candidate=sum(r['complete_candidate'] for r in rows),
                               last_idle=last['idle'],last_reachable=last['reachable'],last_retained=last['retained']))
    write('decisions.csv',marks)
    write('summary.csv',totals)
    print({k:sum(r[k] for r in totals) for k in list(totals[0])[2:-3]})


if __name__=='__main__':
    main()
