"""Run in ros.sh after process closure. No simulation or live controller imports."""
import csv
import json
import sys
from nav.campaign_traffic import measure as encounters
from study.campaign03.grade import HERE,audit


def collect():
    rows=[]
    for job in map(json.loads,(HERE/'status.jsonl').read_text().splitlines()):
        d=HERE/job['id']
        if not (d/'trial.json').exists() or not (d/'exit.json').exists():
            row=dict(id=d.name,reason='missing_trial',qualified=False,failures='incomplete')
        else:
            if not (d/'audit.json').exists():
                try:
                    audit(d)
                except ValueError as e:
                    # Early builds did not distinguish the final drain from a live receipt.
                    # Do not invent a match or credit a score when the archive differs.
                    if str(e)!='Capture and application ledger disagree':
                        raise
                    result=dict(id=d.name,reason=json.loads((d/'trial.json').read_text())['reason'],
                                qualified=False,failures='unmatched_map_receipt')
                    (d/'audit.json').write_text(json.dumps(result,indent=2))
                print(d.name,'scored',flush=True)
            row=json.loads((d/'audit.json').read_text())
            row.pop('checks',None)
            if not (d/'traffic.json').exists():
                encounters(d)
            if (d/'traffic.json').exists():
                traffic=json.loads((d/'traffic.json').read_text())
                for key in ('min_gap_m','min_wall_gap_m','moving_encounters','mutual_waits',
                            'stall_pairs','waits','resumed','traffic_cancels','confirmed_cancels',
                            'reassigned','recovered','end_waiting','ledger_ok'):
                    row[key]=traffic.get(key)
        if job['code']:
            row['qualified']=False
            row['failures']=(row['failures']+' launcher_exit').strip()
        row['launcher_exit']=job['code']
        # An intact trial can still miss any of these independent objectives.
        if 'samples' in row:
            row['qualified_T98']=row['qualified'] and row['T98_s'] is not None
            row['full_map_quality']=row['samples']>0 and row['valid']==row['samples']
            row['all_successes_within_10cm']=(row['within_10cm']==row['successes']
                                                if row['successes'] else None)
            row['control_on_time']=(not (row['missed'] or row['host_late'])
                                    if row['cycles'] else None)
            row['planner_warnings']=sum(log.read_text().count('Planner loop missed')
                                        for log in d.glob('tb[123].log'))
        rows.append(row)
    with (HERE/'results.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)

if __name__=='__main__':
    collect()
