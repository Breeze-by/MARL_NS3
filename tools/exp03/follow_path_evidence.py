"""Join the direct FollowPath actions to independent A0 and Gazebo stop evidence."""

import argparse
import json
from collections import defaultdict
from pathlib import Path


TERMINAL = (4, 5, 6)
FAULT_PREFIX = 'exp03_follow_path_fault_'


def read(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def fault_results(authority, segments):
    events = defaultdict(list)
    for row in authority:
        if row['kind'].startswith(FAULT_PREFIX):
            events[row['kind'][len(FAULT_PREFIX):]].append(row)
    if not events:
        return None
    injections = events['injected']
    result = dict(profiles=events['profile'], injections=injections, missed=events['missed'], verified=False)
    if len(injections) != 1:
        return result
    injected = injections[0]
    key = ('robot', 'token', 'uuid', 'goal_id')

    def same(row):
        return all(row.get(field) == injected[field] for field in key)

    cancel = next((row for row in events['cancel_requested'] if same(row)), {})
    terminal = next((row for row in events['native_terminal'] if same(row)), {})
    actual = next((row for row in segments if same(row)), {})
    if not cancel or not terminal or not actual:
        return dict(result, cancel=cancel, terminal=terminal, actual=actual)
    sequence = (actual['response_g'] is not None and actual['response_g'] <= injected['sim']
                <= cancel['sim'] <= terminal['sim'])
    scoped_cancel = cancel['original_owner_cancel_path'] is True
    if injected['mode'] == 'pose_loss':
        scoped_cancel = (scoped_cancel and injected['coordinate_cache_only'] is True
                         and cancel['reason'] == 'tracking_input_stale' and cancel['withdrawal_active'] is True
                         and cancel['underlying_normal_pose_available'] is True and cancel['ordinary_map_fresh'] is True
                         and cancel['sim'] < injected['withdrawal_end_g'])
    verified = (sequence and scoped_cancel and actual['a0_pre_send_registered'] and actual['accepted']
                and actual['independent_terminal_verified'] and actual['raw_status'] == terminal['raw_status'] == 5
                and terminal['a0_terminal_ack'] is True)
    return dict(result, cancel=cancel, terminal=terminal, actual=actual, verified=verified)


def report(case):
    result = read(case / 'result.json')
    authority = lines(case / 'controller/allocation-events.jsonl')
    registry = read(case / 'a0-direct-safety.json')['registry']
    stop = result['final_request_ownership']
    action_stop = stop['follow_path']

    grants, sends, responses, terminals = {}, {}, {}, {}
    for index, row in enumerate(authority):
        if row.get('action') != 'follow_path':
            continue
        if row['kind'] == 'rl_actual_nav2_goal_request':
            grants[row['request_uuid']] = (index, row)
        elif row['kind'] == 'exp03_follow_path_goal_request':
            sends[row['request_uuid']] = index
        elif row['kind'] == 'rl_actual_nav2_goal_response':
            responses[row['request_uuid']] = row
        elif row['kind'] == 'rl_actual_nav2_goal_result':
            terminals[row['request_uuid']] = row

    acknowledgments = defaultdict(dict)
    for row in registry['events']:
        request, reply = row.get('request', {}), row.get('reply', {})
        if request.get('action') != 'follow_path' or reply.get('ok') is not True:
            continue
        key = (request['uuid'], request['token'], request['robot'])
        acknowledgments[key][request['kind']] = row

    witnessed = defaultdict(set)
    for row in action_stop['terminal_evidence']:
        witnessed[row['robot'], row['uuid']].add(row['status'])

    segments = []
    for uuid, (request_index, request) in grants.items():
        robot, token = request['robot'], request['token']
        ack = acknowledgments[uuid, token, int(robot[2:])]
        response = responses.get(uuid, {})
        terminal = terminals.get(uuid, {})
        raw_status = terminal.get('raw_status')
        matching_ack = next((row for row in authority[request_index + 1:sends.get(uuid, request_index)]
                             if row['kind'] == 'a0_safety_ack' and row.get('request_uuid') == uuid
                             and row.get('original_kind') == 'rl_actual_nav2_goal_request'), {})
        positive = matching_ack.get('safety_ack', {})
        registered = (ack.get('request', {}).get('reply', {}).get('registered') is True
                      and positive.get('registered') is True and positive.get('action') == 'follow_path'
                      and matching_ack.get('not_dispatched') is False)
        accepted = (response.get('accepted') is True and response.get('accepted_uuid') == uuid
                    and ack.get('response', {}).get('request', {}).get('accepted_uuid') == uuid)
        terminal_verified = (raw_status in TERMINAL and witnessed[robot, uuid] == {raw_status}
                             and ack.get('result', {}).get('request', {}).get('raw_status') == raw_status)
        segments.append(dict(robot=robot, goal_id=request['goal_id'], token=token, uuid=uuid,
            endpoint=request['action_endpoint'], local_path_m=request['path'], common_path_m=request['common_path'],
            map_g=request['map_g'], pose_g=request['pose_g'], tf_g=request['tf_g'],
            request_g=request['sim'], response_g=response.get('sim'), terminal_g=terminal.get('sim'),
            raw_status=raw_status, a0_pre_send_registered=registered, accepted=accepted,
            independent_terminal_verified=terminal_verified))

    return dict(case=case.name, session_id=registry['session_id'],
        original_stop_verified=(stop['closed'] is True and result['observed_stop'] is True
                                and result['lifecycle_pause_healthy'] is True),
        follow_path_stop=action_stop,
        no_registry_ownership_left=not any(registry['owned_unknown_or_active'].values()),
        segments=segments, physical_window_s=result['sim_elapsed'],
        fixture_fault=fault_results(authority, segments),
        all_direct_actions_verified=bool(segments) and all(s['a0_pre_send_registered']
            and s['accepted'] and s['independent_terminal_verified'] for s in segments))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = report(args.case)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')


if __name__ == '__main__':
    main()
