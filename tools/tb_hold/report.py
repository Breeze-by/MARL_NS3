"""Read only closed, audited simulation orders. Preserve source and decision times."""
from collections import Counter,defaultdict
import json
from pathlib import Path
import sys

from .robot import STUDY


def read(path):
    return json.loads(path.read_bytes())


def report(order):
    plan = read(order/'plan.json')
    slot, = plan['slots']
    name = slot['identity']
    audit = read(order/'audit'/f'{name}.json')
    comm = read(order/'comm-audit'/f'{name}.json')
    if (plan.get('tb_hold')!=STUDY or comm['state']!='VERIFIED'
            or any(d['session']!=slot['session'] or d['case']!=name for d in (audit,comm))
            or not audit['observed_window_qualified'] or audit['positive_contact']
            or not all(audit['contact'][k] for k in ('ros_qualified','native_qualified'))):
        raise ValueError(f'{order.name}: not a qualified hold window')
    accepted = defaultdict(list)
    for action in audit['actions'].values():
        if action['accepted']:
            accepted[action['decision_id']].append(action['robot'])

    decisions,old,delayed = {},{},{}
    with (order/name/'controller/allocation-events.jsonl').open() as log:
        for line in log:
            if not line.startswith(('{"kind": "traditional_real_decision"', '{"kind": "stale_hq_maps"',
                                    '{"kind": "hq_dispatch_deferred"')):
                continue
            e = json.loads(line)
            index = e['decision_id']
            if e['kind']=='stale_hq_maps':
                old[index] = e['stamps']
            elif e['kind']=='traditional_real_decision':
                decisions[index] = e['observed_state_and_candidates']
            elif e['blocked_robots']:
                delayed[index] = e['blocked_robots']

    maps = []
    for index,stamps in old.items():
        obs = decisions[index]
        if '/merge_map' in stamps and obs['map']['stamp']!=stamps['/merge_map']:
            raise ValueError(f'Wrong map in decision {index}')
        maps.append(dict(decision=index,g=obs['sim_stamp'],held_stamps=stamps,
                         merged_age_s=round(obs['sim_stamp']-obs['map']['stamp'],6),
                         accepted=accepted[index],blocked=delayed.get(index,[])))

    commands_recorded = 'hold_robot.note_command' in (order/'comm/ports.py').read_text()
    robots = {}
    for robot,entry in audit['gateway']['robots'].items():
        motion = entry['ports']['motion']
        events = motion['events']
        counts = Counter(e['kind'] for e in events)
        updates = [e for e in events if e['kind']=='held_mask_replaced']
        limit = motion['mask_age']['limit_ns']
        robots[robot] = dict(max_mask_age_s=motion['mask_age']['max_ns']/1e9,
                             stale_masks=counts['stale_motion_mask'],
                             nonzero_commands=counts['command_with_stale_mask']
                             if commands_recorded else None,
                             first_stale=next((e for e in events if e['kind']=='stale_motion_mask'),None),
                             first_update=next(iter(updates),None),
                             first_within_limit=next((e for e in updates if e['age_ns']<=limit),None))
    return dict(task=order.name,arm=plan['tb_wifi']['mode'] if 'tb_wifi' in plan else plan['tb_comm']['arm'],
                decisions=len(decisions),held_map_slots=maps,blocked_slots=delayed,robots=robots,
                **{k:audit['coverage'][k] for k in ('T95_s','T98_s','status')})


if __name__=='__main__':
    for task in sys.argv[1:]:
        print(json.dumps(report(Path('local-runs')/task),indent=2))
