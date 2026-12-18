"""Post-exit L6 audit on actual Rooms receipts. No bag or controller replay."""
import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
from statistics import median

import numpy as np

from multi_robot_exploration.allocation import KEEP, WAIT
from multi_robot_exploration.joint import _base_slot_mask, choice_to_slot, slot_mask
from multi_robot_exploration.ppo import encode
from tools.exp04.gains import read_actions
from .assignment import select_joint


ROOT = Path(__file__).resolve().parents[2]


def require(ok, context):
    if not ok:
        raise ValueError(f'Rooms audit mismatch: {context}')


def read(path):
    return json.loads(path.read_text())


def receipts(case, *, maps=False):
    task, name = case.parent, case.name
    proof = read(task / 'post-exit' / name / 'proof.json')
    require(proof['all_owners_writers_gone'], 'run still active')
    used = read(task / f'{name}.admission-used.json')
    path = task / 'ready' / f'{name}.json'
    require(sha256(path.read_bytes()).hexdigest() == used['ready_sha256'], 'consumed work order')
    ready = read(path)
    config = ready['exp05_maps'] if maps else ready['exp03_rooms']
    variant = config['assignment_variant'] if maps else config.get('assignment_variant', 'A0')
    session = ready['network']['session_id']
    require(ready['physical_case_id'] == name and 'frontier_variant' not in config
            and ('exp03_rooms' not in ready if maps else config['execution'] == 'nav_lease'), 'case or F0 binding')
    if maps or variant != 'A0':
        binding = ready['coordination_variant']
        entry = 'tools/exp05/maps_hq.py' if maps else 'tools/exp05/rooms_hq.py'
        require(binding['hq_bootstrap'] == entry, 'HQ entry')
        sources = {entry, 'workspace/src/multi_robot_exploration/multi_robot_exploration/joint.py'}
        if variant == 'A0':
            sources.add('net01/room_coordination/plain_selector.py')
        else:
            sources.update(('tools/exp05/assignment.py', 'tools/exp05/rooms_hq.py'))
        for source in sources:
            require(sha256((ROOT / source).read_bytes()).hexdigest()
                    == binding['source_sha256'][source] == ready['exp02']['source_bindings'][source], source)

    events = defaultdict(list)
    with (case / 'controller/allocation-events.jsonl').open() as stream:
        for line in stream:
            event = json.loads(line)
            if event['kind'] in ('exp05_selector_action', 'exp05_selector_applied',
                                 'room_plain_selector_action', 'room_plain_selector_applied',
                                 'traditional_real_decision', 'rl_joint_action',
                                 'gz01_allocation_wall', 'goal_reserved', 'exp03_h11_intent', 'exp03_h11_installed'):
                events[event['kind']].append(event)
    if maps:
        require(not events['exp03_h11_installed'] and not events['exp03_h11_intent'], 'unexpected H1.1')
    else:
        installed, = events['exp03_h11_installed']
        require(installed['session_id'] == session, 'H1.1 session')
    if variant == 'A0':
        require(not events['exp05_selector_action'], 'unexpected new selector')
        if maps:
            events['reference'] = events['room_plain_selector_action']
            return variant, session, events
        with (ROOT / 'local-runs/e05/comparison' / f'{name}.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                require(row['f0_exact'] and row['case'] == name, 'historical receipt')
                events['reference'].append(row['arms'][0])
    else:
        installed, = events['exp05_selector_applied']
        require(not events['room_plain_selector_action'], 'unexpected A0 action')
        for event in (installed, *events['exp05_selector_action']):
            require((event['variant'], event['revision'], event['session_id'])
                    == (variant, 'exp05-f0-c0-v1', session), 'selector installation')
        events['reference'] = events['exp05_selector_action']
    return variant, session, events


def verify(case, d, logged, joint, obs, variant):
    seq = d['decision_id']
    with np.load(case / 'controller/policy-trace' / Path(d['input_npz']).name) as trace:
        obs['map']['cells'] = trace['received_shared_cells']
        obs['candidate_conflicts'] = tuple(map(tuple, obs['candidate_conflicts']))
        require(np.array_equal(obs['map']['origin'], trace['received_origin'])
                and obs['map']['resolution'] == trace['received_resolution']
                and np.array_equal(encode(obs), trace['encoded_inputs']), (seq, 'observation'))
        if variant != 'A0':
            _, audit = select_joint(obs, variant)
            expected = json.loads(json.dumps(audit, allow_nan=False))
            require(all(logged[k] == v for k, v in expected.items() if k not in ('raw_ms', 'admission_ms'))
                    and (logged['decision_id'], logged['map_version']) == (seq, obs['map_version']),
                    (seq, 'selector, raw intent, solver or C0 admission'))
        choices = logged['choices']
        require(choices == d['choices'] == d['raw_choices'] == joint['choices']
                and seq == obs['decision_id'] == joint['decision_id']
                and joint['map_version'] == obs['map_version'], (seq, 'PolicyTrace action'))
        masks = [slot_mask(obs, i, choices[:i]) for i in range(3)]
        base = [_base_slot_mask(obs, i, choices[:i]) for i in range(3)]
        slots = [choice_to_slot(c) for c in choices]
        require(np.array_equal(slots, trace['slots']) and all(mask[s] for mask, s in zip(masks, slots))
                and np.array_equal(masks, trace['conditional_masks'])
                and np.array_equal(masks, d['actual_conditional_masks'])
                and np.array_equal(base, d['original_conditional_masks']), (seq, 'conditional masks'))


def analyze(case, *, maps=False):
    variant, session, events = receipts(case, maps=maps)
    report = read(case.parent / f'analysis-{case.name}' / 'summary.json')
    _, actions = read_actions(case)
    intents = {(e['decision_id'], e['robot']): e for e in events['exp03_h11_intent']}
    reservations = {(e['decision_id'], e['robot']): e for e in events['goal_reserved']}
    require(len(intents) == len(events['exp03_h11_intent']) and len(reservations) == len(events['goal_reserved']),
            'duplicate intent or reservation')
    robots, decisions, reserved = defaultdict(Counter), [], {}
    dispatch_slots = {}
    for d, logged, joint, clock in zip(events['traditional_real_decision'], events['reference'],
                                        events['rl_joint_action'], events['gz01_allocation_wall'], strict=True):
        seq, obs = d['decision_id'], d['observed_state_and_candidates']
        verify(case, d, logged, joint, obs, variant)
        if maps and variant == 'A0':
            from room_coordination import plain_selector
            installed, = events['room_plain_selector_applied']
            action, utility, count = plain_selector.select_joint(obs)
            require(installed['revision'] == logged['revision'] == plain_selector.REVISION
                    and list(action.choices) == logged['choices'] and utility == logged['utility_m2_per_sim_s']
                    and count == logged['legal_joint_assignments'], (seq, 'recomputed A0'))
            logged = dict(logged, raw_choices=logged['choices'], raw_conflicts=[])
        require(clock['allocation_start_sim'] == obs['sim_stamp'] and clock['state'] == 'applied',
                (seq, 'allocation clock'))
        row = dict(decision_id=seq, g=obs['sim_stamp'], raw=logged['raw_choices'], choices=d['choices'],
                   dispatch=list(joint['choices']) if maps else joint['dispatch_choices'],
                   allocation_wall_s=clock['allocation_wall_s'],
                   policy_wall_s=d['policy_wall_s'], raw_conflicts=logged['raw_conflicts'], intents={})
        if variant == 'A0':
            selector = events['room_plain_selector_action'][seq-1]
            require(selector['choices'] == d['choices'] and selector['decision_id'] == seq, 'A0 selection')
        else:
            row.update(raw_ms=logged['raw_ms'], admission_ms=logged['admission_ms'])
        for i, (r, raw, choice, dispatch) in enumerate(zip(
                obs['robots'], row['raw'], row['choices'], row['dispatch'], strict=True)):
            robot = r['id']
            key, stats = (seq, robot), robots[robot]
            stats.update(raw_selected=int(raw >= 0), raw_wait=int(raw == WAIT), changed=int(raw != choice),
                         selected=int(choice >= 0), keep=int(choice == KEEP), wait=int(choice == WAIT))
            if choice < 0:
                require(dispatch == choice, (key, 'KEEP/WAIT changed'))
                continue
            point = obs['candidates'][choice]
            stats.update(path_m=point['path_cost_estimate_m'], remaining_m=point['remaining_shared_path_m'])
            row['intents'][robot] = dict(target=point['position'])
            if maps:
                # Plain C0 has no H1.1 dispatch event. Only a matched UUID
                # request below can confirm a positive dispatch.
                row['dispatch'][i] = None
            else:
                intent = intents.pop(key)
                disposition = intent['disposition']
                require(intent['intent_index'] == choice and intent['target'] == point['position']
                        and dispatch == (WAIT if disposition == 'defer' else choice), (key, 'H1.1 decision'))
                stats[disposition] += 1
                row['intents'][robot].update(disposition=disposition, reason=intent['reason'])
                if disposition == 'defer':
                    stats['defer_'+intent['reason']] += 1
                    continue
            if robot in joint['rejected']:
                stats['rejected'] += 1
                row['intents'][robot]['rejected'] = joint['rejected'][robot]
            else:
                goal = reservations.pop(key)
                require(goal['target'] == point['position'] and goal['token'] == r['task_token']+1, key)
                stats['reserved'] += 1
                reserved[robot, goal['token']] = goal
                if maps:
                    dispatch_slots[robot, goal['token']] = row, i
                row['intents'][robot]['token'] = goal['token']
        decisions.append(row)
    require(decisions and not intents and not reservations, 'unbound decisions')

    observed = {g['uuid']: g for g in report['task_goals']}
    require(observed.keys() == actions.keys(), 'UUID set')
    for uuid, action in actions.items():
        robot, token = action['robot'], action['token']
        goal, evidence = reserved.pop((robot, token)), observed[uuid]
        require(goal['decision_id'] == action['decision_id'] and goal['target'] == action['goal']
                == evidence['requested_merge_map_target'] and (robot, token) == (evidence['robot'], evidence['token']),
                (uuid, 'requested goal'))
        stats = robots[robot]
        stats['requested'] += 1
        if maps:
            row, i = dispatch_slots[robot, token]
            row['dispatch'][i] = row['choices'][i]
            row['intents'][robot]['request_uuid'] = uuid
        action['observer_outcome'] = evidence['outcome']
        if action.get('accepted'):
            stats['accepted'] += 1
            stats[{4: 'succeeded', 5: 'canceled', 6: 'aborted', None: 'open_at_cutoff'}[action.get('raw_status')]] += 1
            stats['active_s'] += action.get('terminal_g', report['window_g'][1]) - action['response_g']
    totals = Counter()
    for robot, stats in robots.items():
        stats['motion_m'] = report['robot_motion'][robot]['measured_path_length_m']
        totals.update(stats)
    totals.update(decisions=len(decisions), raw_conflict_pairs=sum(len(d['raw_conflicts']) for d in decisions))
    timing = {}
    for key in ('allocation_wall_s', 'policy_wall_s', 'raw_ms', 'admission_ms'):
        if key in decisions[0]:
            times = [row[key] for row in decisions]
            timing[key] = dict(median=median(times), maximum=max(times), total=sum(times))
    return dict(case=case.name, variant=variant, session=session, totals=totals, robots=robots, timing=timing,
                decisions=decisions, actions=actions, reserved_without_request=list(reserved.values()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('cases', type=Path, nargs='+')
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for case in args.cases:
        result = analyze(case)
        with (args.output / f'{case.name}.json').open('x') as stream:
            json.dump(result, stream, indent=2, allow_nan=False)
            stream.write('\n')
        print(case.name, result['variant'], json.dumps(result['totals'], ensure_ascii=False))
