"""Offline timing screen of the released 5 s good/Light runs.

Use the original C91 callback's monotonic entry/return, projected between the
adjacent R92 Wi-Fi clock anchors. The C91 ROS clock can be frozen inside the
callback. Use local robot clock stamps for the separate goal-age deadline.
Each observed slot is tested in isolation. Shorter schedules can change the
trajectories, CPU load, input ages and action sequence. No new slots are run.
"""
from bisect import bisect_right
import csv
import json
from math import ceil
from pathlib import Path

from tools.tb_wifi.radio import project


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'results/tb-rate'
NS = 1_000_000_000
ROBOTS = ('tb1','tb2','tb3')


def historical():
    with (ROOT/'results/tb-light/attempts.csv').open() as stream:
        selected = [r for r in csv.DictReader(stream)
                    if r['arm']=='good' and r['profile']=='light'
                    and r['outcome'] in ('reached','not_reached_within_budget')]
    if sorted(r['block'] for r in selected)!=sorted(f'{m}{i}' for m in 'xzp' for i in (1,2,3)):
        raise ValueError('Expected one qualified good/Light run per original block')
    return selected


def observed_ticks(row):
    task = ROOT/'local-runs'/row['task']
    case = task/row['case']
    audit = json.loads((task/'audit'/f'{case.name}.json').read_bytes())
    startup = json.loads((case/'controller/startup_gate.json').read_bytes())
    if (audit['session']!=int(row['session']) or not audit['observed_window_qualified']
            or startup['contract']['decision_period_ns']!=5*NS):
        raise ValueError(f'{task}: unexpected session or allocation clock')
    with (case/'wifi/anchors.csv').open() as stream:
        sim,wall = zip(*((int(a['sim_ns']),int(a['monotonic_ns'])) for a in csv.DictReader(stream)))

    def r92(t):
        i = bisect_right(wall,t)
        if not 0<i<len(wall):
            raise ValueError(f'{task}: unbracketed callback')
        return project(sim[i-1],sim[i],wall[i-1],wall[i],t)

    goal_ages = {}
    for robot in ROBOTS:
        events = audit['gateway']['robots'][robot]['ports']['motion']['events']
        issued = {e['uuid']:e['goal_ns'] for e in events if e['kind']=='pending'}
        for event in events:
            if event['kind']!='accepted':
                continue
            uid = event['uuid']
            request = audit['actions'][uid]
            if request['robot']!=robot:
                raise ValueError(f'{uid}: different goal owner')
            goal_ages[request['decision_id'],robot] = event['sim_ns']-issued[uid]
    if len(goal_ages)!=len(audit['actions']):
        raise ValueError(f'{task}: not every historical request has a local acceptance')
    attempts = [e for e in startup['events'] if e['kind']=='decision_attempt']
    for attempt,d in zip(attempts,audit['decisions'],strict=True):
        due = attempt['planned_sim_ns']
        if due!=round(d['g']*NS) or not attempt['attempted']:
            raise ValueError(f'{task}: mismatched physical decision')
        begin,finish = attempt['monotonic_ns'],attempt['callback_return_monotonic_ns']
        entered,returned = r92(begin),r92(finish)
        # KEEP (-1) retains a busy robot; WAIT and all numbered choices are idle.
        idle = sum(c!=-1 for c in d['choices'])
        yield dict(task=task.name,block=row['block'],decision=d['decision_id'],g=due/NS,
                   idle=idle,allocation_host_s=d['allocation_wall_s'],callback_host_s=(finish-begin)/NS,
                   entry_offset_s=(entered-due)/NS,callback_r92_s=(returned-entered)/NS,
                   return_from_slot_s=(returned-due)/NS,
                   **{f'{r}_accept_age_s':goal_ages[d['decision_id'],r]/NS
                      if (d['decision_id'],r) in goal_ages else None for r in ROBOTS})


def distribution(rows):
    for key in ('allocation_host_s','callback_host_s','callback_r92_s','return_from_slot_s','accept_age_s'):
        values = ([x for row in rows for x in ages(row)] if key=='accept_age_s' else [r[key] for r in rows])
        if values:
            values.sort()
            for pct in (50,95,100):
                yield f'{key}_p{pct}',values[ceil(pct*len(values)/100)-1]


def ages(row):
    return [row[k] for k in (f'{r}_accept_age_s' for r in ROBOTS) if row[k] is not None]


def screen(label, rows):
    goals = [x for row in rows for x in ages(row)]
    tasks = {r['task'] for r in rows}
    for ms in range(100,1001,100):
        deadline = ms/1000
        returns = sum(r['return_from_slot_s']<deadline for r in rows)
        accepts = sum(age<deadline for age in goals)
        late = [r for r in rows if r['return_from_slot_s']>=deadline or any(x>=deadline for x in ages(r))]
        both = len(rows)-len(late)
        yield dict(group=label,period_s=deadline,ticks=len(rows),returns_before_deadline=returns,
                   accepted_goals=len(goals),accepts_before_deadline=accepts,
                   ticks_meeting_both=both,share_meeting_both=both/len(rows),
                   tasks=len(tasks),tasks_all_group_ticks_fit=len(tasks-{r['task'] for r in late}))


def write(name, rows):
    with (OUT/name).open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})


def main():
    ticks,blocks = [],[]
    for row in historical():
        series = list(observed_ticks(row))
        ticks.extend(series)
        blocks.append(dict({k:row[k] for k in ('block','task','case','map','physics_seed','wifi_seed',
                                               'session','retest_of','outcome','T95_s','T98_s')},
                           ticks=len(series),all_busy=sum(not r['idle'] for r in series),
                           goals=sum(len(ages(r)) for r in series),**dict(distribution(series))))
    groups = {'all':ticks,'busy':[t for t in ticks if not t['idle']],
              'idle':[t for t in ticks if t['idle']]}
    groups.update({m:[t for t in ticks if t['block'][0]==m] for m in 'xzp'})
    groups.update({r['block']:[t for t in ticks if t['task']==r['task']] for r in blocks})
    OUT.mkdir(exist_ok=True)
    write('historical-ticks.csv',ticks)
    write('historical-blocks.csv',blocks)
    write('historical-budgets.csv',[row for k,rr in groups.items() if rr for row in screen(k,rr)])
    for label in ('all','busy','idle','x','z','p'):
        print(label,len(groups[label]),dict(distribution(groups[label])))


if __name__=='__main__':
    main()
