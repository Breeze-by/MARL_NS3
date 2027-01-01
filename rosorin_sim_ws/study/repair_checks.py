"""Per-car checks for the closed rerun, independent of the original verdict."""
from collections import Counter
import csv
import json

from .nav_incidents import RUNS, inspect
from .radio import OUT, attempts
from tools.tb_rate.budget import write


def checks(spec):
    task = RUNS/spec['task']
    case = task/spec['case']
    marker = json.loads((case/'rosorin-clock-ready.json').read_text())
    startup = [json.loads(line) for line in (case/'rosorin-startup.jsonl').read_text().splitlines()]
    release, = (r for r in startup if r['monotonic']==marker['monotonic'])
    readers = {f'/tb{i}/{topic}' for i in (1,2,3) for topic in ('odom','tf')}
    if marker['session_id']!=int(spec['session']) or set(release['motion_readers'])!=readers:
        raise ValueError(f'{task}: incomplete motion readers at release')
    report = task/'audit'/f'{case.name}.json'
    gateway = json.loads(report.read_bytes())['gateway'] if report.exists() else None
    bursts = Counter()
    if gateway:
        for frame in json.loads((case/'ros-delay-queue.json').read_bytes())['frames']:
            if frame['flow'] in (33,53,73):
                bursts[frame['flow'],frame['release_sim_ns']] += 1
    for row in inspect(task.name):
        robot = row['robot']
        row.update(arm=spec['arm'],seed=spec['seed'],readers_before_spawn=len(readers))
        if gateway:
            audit = gateway['continuity']
            for name in ('odom','tf'):
                data = audit['uplinks'][f'/{robot}/{name}']
                row[f'{name}_preflight'] = data['observed'].get('preflight',0)
                row[f'{name}_preflight_unmatched'] = data['unmatched_observer'].get('preflight',0)
            car = gateway['robots'][robot]
            maps = audit['shared_maps'][robot]
            batches = [n for (flow,_),n in bursts.items() if flow==20*int(robot[-1])+13]
            row.update(link_sent=sum(batches),same_tick_batches=sum(n>1 for n in batches),
                       max_batch=max(batches,default=0),gateway_received=maps['gateway']['received'],
                       port_forwarded=car['ports']['to_robot'][f'/{robot}/shared_navigation/link_map'],
                       relay_received=maps['relay']['received'],
                       active_unmatched=maps['relay']['phases']['autonomy'].get('unmatched',0),
                       unresolved=maps['relay']['unresolved_phase'])
        yield row


if __name__ == '__main__':
    with (OUT.parent/'radio30/schedule.csv').open() as stream:
        original = list(csv.DictReader(stream))
    rows = attempts()
    keys = ('case','seed','platform','arm')
    if [[r[k] for k in keys] for r in rows if not r.get('retry_of')] != [[r[k] for k in keys] for r in original]:
        raise ValueError('Rerun no longer matches the original design')
    result = []
    for spec in rows:
        if (RUNS/spec['task']/'post-exit'/spec['case']/'proof.json').is_file():
            result.extend(checks(spec))
    write(OUT/'repair_checks.csv',result)
