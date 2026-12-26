"""Read only audited pairs. Check initial assignments, success and recovery delivery.

The source of a success is the first car-port status 4 for that UUID, on
the simulation clock. A missed slot needs the same still-active UUID in
the actual central snapshot, not simply different counts of KEEP or WAIT.
"""
from collections import defaultdict
import csv
import json
import re

import numpy as np

from tools.tb_hold.allocation import RUNS,RESULTS
from tools.tb_hold.paired import first_sent_xy,read,write
from tools.tb_sync.inputs import read as raw
from tools.tb_comm.metrics import NS

OUT = RESULTS/'tb-light'
CAPTURE = re.compile(rb'\{"kind": "action_CDR_capture", [^{}]*?"flow": (226|246|266), '
                     rb'[^{}]*?"cdr_sha256": "([0-9a-f]{64})"')


def feedback(case,audit,end,first):
    events = read(case/'light-uplink.json')['robots']
    ports = read(case/'robot-ports.json')['robots']
    initial,changes = [],[]
    for robot,log in events.items():
        published = ports[robot]['feedback_publications']
        index = 0
        for stamp,uid,owner,count,reason,sent in log['feedback']:
            if stamp is not None and stamp<end:
                initial.append(stamp)
                if reason=='recovery':
                    if uid!=owner or audit['actions'][uid]['robot']!=robot:
                        raise ValueError(f'{case}: recovery belongs to a different goal')
                    changes.append((robot,uid,count,index,published[index][1] if sent else None))
            index += sent
        if index!=len(published):
            raise ValueError(f'{case}: incomplete feedback trace')
    captured = defaultdict(list)
    if changes:
        # Compare ordered per-car publications, including identical payloads.
        for m in CAPTURE.finditer(raw(case/'network-gateway.json')):
            captured[f'tb{(int(m[1])-200)//20}'].append(m[2].decode())
        for robot,entries in audit['gateway']['continuity']['feedback'].items():
            if len(captured[robot])!=entries['received']:
                raise ValueError(f'{case}: incomplete gateway feedback evidence')
    received = sum(bool(digest) and i<len(captured[r]) and captured[r][i]==digest
                   for r,_,_,i,digest in changes)
    return dict(first_feedback_g=min(initial)/NS if initial else None,
                feedback_by_first=sum(t<=first for t in initial),recoveries=len(changes),
                recovery_published=sum(d is not None for *_,d in changes),
                recovery_captured=received,
                recovery_ids='|'.join(f'{r}:{uid}:{count}' for r,uid,count,_,_ in changes))


def inspect(task,case,profile):
    folder = RUNS/task
    path = folder/case
    audit = read(folder/'audit'/f'{case}.json')
    proof = read(folder/'comm-audit'/f'{case}.json')
    if (not audit['observed_window_qualified'] or proof['state']!='VERIFIED'
            or proof['session']!=audit['session'] or proof['evidence']['light']['profile']!=profile):
        raise ValueError(f'{task}: unqualified or mismatched order')
    end = round(audit['actual_window']['end']*NS)
    decisions = []
    with (path/'controller/allocation-events.jsonl').open() as stream:
        for line in stream:
            if line.startswith('{"kind": "traditional_real_decision"'):
                decisions.append(json.loads(line)['observed_state_and_candidates'])
    first = round(decisions[0]['sim_stamp']*NS)
    terminal,local,crossings = [],{},[]
    for robot,trace in audit['gateway']['continuity']['action_status'].items():
        for e in trace['trace']:
            for uid,state in e['states']:
                if state==4 and e['clock_ns']<end and uid in audit['actions']:
                    local.setdefault(uid,e['clock_ns'])
    for uid,t in local.items():
        action = audit['actions'][uid]
        robot = action['robot']
        done = end
        if action.get('raw_status')==4:
            done = round(action['terminal_g']*NS)
            terminal.append((done-t)/NS)
        for obs in decisions:
            tick = round(obs['sim_stamp']*NS)
            if t<tick<=done:
                state = obs['robots'][int(robot[-1])-1]
                if state['state']=='active' and state['action_uuid']==uid:
                    crossings.append(f'{robot}:{uid}:G{tick/NS:g}')
    stalls = read(path/'controller/nav-progress-guard.json')['events']
    row = dict(task=task,profile=profile,decisions=len(decisions),
               first_map_g=decisions[0]['map']['stamp'],first_targets=first_sent_xy(audit),
               local_successes=len(local),success_received=len(terminal),
               max_success_gap_s=max(terminal,default=None),
               missed_robot_slots=len(crossings),missed_ids='|'.join(crossings),
               progress_cancels=sum(e['kind']=='stall_failed_target_after_real_canceled' for e in stalls),
               **feedback(path,audit,end,first))
    with np.load(path/'controller/policy-trace/0001.npz') as archive:
        return row,archive['received_shared_cells'],archive['received_origin'],archive['received_resolution']


def main():
    with (OUT/'attempts.csv').open() as stream:
        cases = {r['task']:r['case'] for r in csv.DictReader(stream)}
    with (OUT/'pairs.csv').open() as stream:
        pairs = [r for r in csv.DictReader(stream) if r['cohort']=='with_retests' and r['qualified']=='True']
    rows = []
    for p in pairs:
        a,b = [inspect(p[k],cases[p[k]],k) for k in ('compact','light')]
        if (a[1].shape!=b[1].shape or not np.array_equal(a[2],b[2]) or a[3]!=b[3]):
            raise ValueError(f"Different grid coordinates in {p['block']}")
        same = a[0]['first_targets']==b[0]['first_targets']
        if str(same)!=p['first_sent_same']:
            raise ValueError('First assignment differs from pair report')
        for data in (a,b):
            rows.append(dict(arm=p['arm'],block=p['block'],first_sent_same=same,
                             changed_first_cells=int(np.count_nonzero(a[1]!=b[1])),**data[0]))
    write(OUT/'decisions.csv',rows)


if __name__=='__main__':
    main()
