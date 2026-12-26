"""Describe primary roaming incidents only. Never grant task eligibility.

Use local goal ownership and independent motion samples from closed runs.
Do not use remote feedback or shared map completeness to infer motion.
"""
import argparse
import csv
from pathlib import Path

from tools.tb_roam.audit import verify
from .wireless import NS, ROBOTS, read, tracks, write


def incidents(schedule):
    with schedule.open() as stream:
        planned = list(csv.DictReader(stream))
    seen = set()
    for slot in planned:
        block = slot['block']
        if slot['arm']!='roam' or block in seen:
            continue
        seen.add(block)
        task = schedule.parent.parent/slot['task']
        case = task/slot['case']
        proof = read(task/'post-exit'/case.name/'proof.json')
        base = dict(task=task.name,block=block,case=case.name,session=slot['session'])
        if proof['original_run_error'] or not all(proof[k] for k in (
                'copy_complete','original_safe_stop','owned_requests_closed')):
            for robot in ROBOTS:
                yield dict(base,robot=robot,observed=False,exclusion=proof['original_run_error'] or 'incomplete closure')
            continue
        audit = read(task/'audit'/f'{case.name}.json')
        if audit['session']!=int(slot['session']) or audit['gateway']['wifi']['mode']!='roam':
            raise ValueError(f'{case}: mismatched order')
        errors = audit['gateway']['continuity']['errors']
        issues = [k for k in ('feedback','link_map') if any(k in err for err in errors)]
        original = task/'comm-audit'/f'{case.name}.json'
        review = task/'comm-review'/original.name
        base.update(continuity_gaps='+'.join(issues),window_qualified=audit['observed_window_qualified'],
                    comm_audit=read(original)['state'] if original.exists() else 'not_run',
                    comm_review=read(review)['state'] if review.exists() else None)
        end = round(audit['actual_window']['end']*NS)
        try:
            radio = verify(case/'wifi','roam',end)
        except ValueError as error:
            for robot in ROBOTS:
                yield dict(base,robot=robot,observed=False,exclusion=str(error))
            continue
        observe = tracks(case,audit)
        for robot,ev in radio['robots'].items():
            start = ev['switch_ns']/NS
            stop = max(ev[d]['after']['rx_ns'] for d in ('up','down'))/NS
            m = observe(robot,start,stop,split_motion=True)
            if abs(m['observed_s']-(stop-start))>1e-6:
                yield dict(base,robot=robot,observed=False,exclusion='incomplete trajectory')
                continue
            yield dict(base,observed=True,exclusion=None,
                       first_assoc_g=ev['reassoc_ns']/NS,stable_assoc_g=ev['stable_reassoc_ns']/NS,
                       stable_assoc_s=(ev['stable_reassoc_ns']-ev['switch_ns'])/NS,
                       both_tcp_s=stop-start,
                       up_id=ev['up']['after']['id'],down_id=ev['down']['after']['id'],
                       moving_s=m['observed_s']-m['stationary_s'],
                       active_moving_s=m['active_s']-m['active_stationary_s'],**m)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('schedule',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    data = list(incidents(args.schedule))
    args.output.mkdir(parents=True,exist_ok=True)
    write(args.output/'incident-motion.csv',data)
