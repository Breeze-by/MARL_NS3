"""Offline F1/A2/C0 decisions in paired runs, restricted to shared allocation slots.

Use the central merge_map frame and metric XY rounded to 1 mm. Candidate
indices are local to a decision. Only an actual UUID request is a dispatch.
KEEP and WAIT are different choices but neither sends another target.
"""
import csv
from collections import defaultdict
from functools import lru_cache
import json
from math import dist
from pathlib import Path

from .paired import read, write


ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT/'local-runs'
RESULTS = ROOT/'results'
ROBOTS = ('tb1','tb2','tb3')
SIDES = ('control','treatment')
CHANGES = ('raw_changed','intent_changed','sent_changed','set_changed',
           'same_robot_changed','large_shift','exact_reassigned','near_reassigned')


def xy(point):
    return tuple(round(v,3) for v in point[:2]) if point is not None else (None,None)


def choice(obs, index):
    if index<0:
        return {-1:'KEEP',-2:'WAIT'}[index],None,None
    candidate = obs['candidates'][index]
    if candidate['index']!=index or candidate['frame']!='merge_map':
        raise ValueError('Expected an indexed merge_map candidate')
    return 'NEW',*xy(candidate['position'])


@lru_cache(maxsize=None)
def load(task,case):
    folder = RUNS/task
    audit = read(folder/'audit'/f'{case}.json')
    if (not audit['observed_window_qualified'] or audit['positive_contact']
            or not all(audit['contact'][k] for k in ('ros_qualified','native_qualified'))):
        raise ValueError(f'{task}: unqualified window')
    data = {}
    decisions = {d['decision_id']:d for d in audit['decisions']}
    with (folder/case/'controller/allocation-events.jsonl').open() as stream:
        for line_no,line in enumerate(stream,1):
            if not line.startswith('{"kind": "traditional_real_decision"'):
                continue
            event = json.loads(line)
            seq = event['decision_id']
            d,obs = decisions[seq],event['observed_state_and_candidates']
            if obs['map']['frame']!='merge_map' or d['g']!=obs['sim_stamp']:
                raise ValueError(f'{task}: unmatched decision {seq}')
            records = data[seq] = {}
            for i,r in enumerate(obs['robots']):
                name = r['id']
                pose_x,pose_y = xy(r['pose'])
                held_x,held_y = xy(r['target'])
                raw,rx,ry = choice(obs,d['raw'][i])
                intent,x,y = choice(obs,d['choices'][i])
                uid = d['intents'].get(name,{}).get('request_uuid')
                action = audit['actions'][uid] if uid else {}
                sx,sy = xy(action.get('goal'))
                if uid and (action['decision_id']!=seq or action['robot']!=name or (sx,sy)!=(x,y)):
                    raise ValueError(f'{task}: unmatched goal {uid}')
                records[name] = dict(g=d['g'],line=line_no,trace=Path(event['input_npz']).name,
                    pose_x=pose_x,pose_y=pose_y,yaw=r['pose'][2] if r['pose'] else None,
                    state=r['state'],held_x=held_x,held_y=held_y,
                    map_stamp_g=obs['map']['stamp'],map_age_s=d['g']-obs['map']['stamp'],
                    raw=raw,raw_x=rx,raw_y=ry,intent=intent,intent_x=x,intent_y=y,
                    sent=bool(uid),sent_x=sx,sent_y=sy,uuid=uid,request_g=action.get('request_g'),
                    accepted=action.get('accepted'),response_g=action.get('response_g'))
    if data.keys()!=decisions.keys():
        raise ValueError(f'{task}: incomplete decision trace')
    return audit['map'],audit['fixed_seeds']['physics_seed'],data


def reassigned(a,b):
    """Exact first, then nearest within 0.5 m. Tie-break toward the same car."""
    matches = []
    for i,l in a.items():
        for j,r in b.items():
            if l['sent'] and r['sent']:
                gap = dist((l['sent_x'],l['sent_y']),(r['sent_x'],r['sent_y']))
                if gap<=.5+1e-9:
                    matches.append((round(gap,9),i!=j,i,j))
    left,right = set(),set()
    exact,near = [],[]
    for gap,changed,i,j in sorted(matches):
        if i in left or j in right:
            continue
        left.add(i)
        right.add(j)
        if changed:
            (near if gap else exact).append(f'{i}>{j}')
    return exact,near


def analyze(arm, block, control, treatment, case, start_g=20.):
    """Return pair, shared slots and shared robot-slots as flat CSV records."""
    ca,cb = (case,case) if isinstance(case,str) else case
    layout,seed,base = load(control,ca)
    other,seed2,trial = load(treatment,cb)
    if (layout,seed)!=(other,seed2):
        raise ValueError(f'{arm} {block}: unmatched map or physics seed')
    common = dict(arm=arm,block=block,control=control,treatment=treatment,
                  physics_seed=seed,control_case=ca,treatment_case=cb)
    slots,robots = [],[]
    for seq in sorted(base.keys() & trial.keys()):
        a,b = base[seq],trial[seq]
        g = round(a['tb1']['g'],6)
        if abs(g-b['tb1']['g'])>.011:
            raise ValueError(f'{arm} {block}: inconsistent clock at {seq}')
        meta = dict(common,decision_id=seq,g=g,pre=g<start_g if start_g is not None else None)
        cars = []
        for name in ROBOTS:
            l,r = a[name],b[name]
            row = dict(meta,robot=name)
            for side,values in zip(SIDES,(l,r)):
                row.update({f'{side}_{k}':v for k,v in values.items()})
            for field in ('raw','intent','sent'):
                row[field+'_changed'] = any(l[k]!=r[k] for k in (field,field+'_x',field+'_y'))
            shift = None
            if l['sent'] and r['sent']:
                shift = dist((l['sent_x'],l['sent_y']),(r['sent_x'],r['sent_y']))
            row.update(target_shift_m=shift,large_shift=shift is not None and shift>.5+1e-9)
            cars.append(row)
        robots.extend(cars)
        x,y = ['|'.join(n for n in ROBOTS if side[n]['sent']) for side in (a,b)]
        exact,near = reassigned(a,b)
        slots.append(dict(meta,control_robots=x,treatment_robots=y,set_changed=x!=y,
            same_robot_changed=any(r['target_shift_m'] for r in cars),
            exact_reassigned=bool(exact),near_reassigned=bool(near),
            exact_transfers='|'.join(exact),near_transfers='|'.join(near),
            **{k:any(r[k] for r in cars) for k in ('raw_changed','intent_changed','sent_changed','large_shift')}))
    pair = dict(common,common_slots=len(slots),intervention_g=start_g)
    for k in ('raw','intent','sent'):
        pair[f'first_{k}_g'] = next((s['g'] for s in slots if s[k+'_changed']),None)
        pair[f'pre_{k}_changed'] = (any(s['pre'] and s[k+'_changed'] for s in slots)
                                   if start_g is not None else None)
    for key in CHANGES:
        pair[key+'_slots'] = sum(s[key] for s in slots)
    for side in SIDES:
        for k in ('sent','accepted'):
            pair[side+'_'+k] = sum(bool(r[side+'_'+k]) for r in robots)
        for action in ('NEW','KEEP','WAIT'):
            pair[side+'_'+action.lower()] = sum(r[side+'_intent']==action for r in robots)
    pair.update(both_sent=sum(r['target_shift_m'] is not None for r in robots),
                changed_targets=sum(bool(r['target_shift_m']) for r in robots),
                large_shifts=sum(r['large_shift'] for r in robots))
    # Align each car's first N dispatches too, to separate a one-slot delay
    # from a different destination. Both sequences end at the shared horizon.
    shifts = []
    for name in ROBOTS:
        sequences = [[(r[side+'_sent_x'],r[side+'_sent_y']) for r in robots
                      if r['robot']==name and r[side+'_sent']] for side in SIDES]
        shifts.extend(dist(x,y) for x,y in zip(*sequences))
    pair.update(ordinal_compared=len(shifts),ordinal_large_shifts=sum(d>.5+1e-9 for d in shifts))
    return pair,slots,robots


def summary(arm,pairs):
    row = dict(arm=arm,pairs=len(pairs))
    for metric in ('common_slots','both_sent','changed_targets','large_shifts',
                   'ordinal_compared','ordinal_large_shifts','control_sent','treatment_sent',
                   'control_accepted','treatment_accepted'):
        row[metric] = sum(p[metric] for p in pairs)
    for key in CHANGES:
        counts = [p[key+'_slots'] for p in pairs]
        row[key+'_pairs'] = sum(n>0 for n in counts)
        row[key+'_slots'] = sum(counts)
    row['ordinal_large_pairs'] = sum(p['ordinal_large_shifts']>0 for p in pairs)
    row['first_slot_changed_pairs'] = sum(p['first_sent_g']==25 for p in pairs)
    row['pre_sent_changed_pairs'] = (sum(p['pre_sent_changed'] for p in pairs)
                                     if all(p['pre_sent_changed'] is not None for p in pairs) else None)
    return row


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def repeat_plans(control,treatment):
    plans = [read(RUNS/name/'plan.json') for name in (control,treatment)]
    if [p.pop('map_delay_ns') for p in plans]!=[0,None]:
        raise ValueError('Expected instrumented zero delay and ordinary good Wi-Fi')
    for p in plans:
        del p['task'],p['slots'][0]['session'],p['tb_wifi']['session']
    if plans[0]!=plans[1] or plans[0]['tb_wifi']['mode']!='good':
        raise ValueError(f'Nominal conditions differ: {control}, {treatment}')


def comparisons():
    map_controls,radio_controls = {},{}
    for folder,filename in [('tb-hold-delay','pairs-retest.csv'),
                            ('tb-wifi-motion/single','pairs-retest.csv'),
                            ('tb-wifi-motion/dual','pairs-retest-reviewed.csv')]:
        path = RESULTS/folder
        source = rows(path/'attempts.csv')
        tasks = {r['task']:r['case'] for r in source}
        for row in rows(path/filename):
            if row['qualified']!='True':
                continue
            arm,block,c = row.get('arm','map:5'),row['block'],row['control']
            t = row['delayed'] if arm=='map:5' else row['treatment']
            if arm=='map:5':
                map_controls[block] = c
            elif arm=='burst':
                radio_controls[block] = c
            yield arm,block,c,t,(tasks[c],tasks[t]),{'burst':25.5,'roam':27}.get(arm,20.)
    for block,c in map_controls.items():
        t = radio_controls[block]
        repeat_plans(c,t)
        yield 'nominal_repeat',block,c,t,block+'f1a2',None


def main():
    output = RESULTS/'tb-allocation'
    output.mkdir(parents=True,exist_ok=True)
    pairs,slots,robots = [],[],[]
    groups = defaultdict(list)
    for params in comparisons():
        p,s,r = analyze(*params)
        pairs.append(p)
        slots.extend(s)
        robots.extend(r)
        groups[p['arm']].append(p)
    write(output/'pairs.csv',pairs)
    write(output/'slots.csv',slots)
    write(output/'robots.csv',robots)
    write(output/'summary.csv',[summary(k,v) for k,v in groups.items()])


if __name__=='__main__':
    main()
