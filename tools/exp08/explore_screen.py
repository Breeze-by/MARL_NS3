"""Screen retained F1 route pairs against actual wait-site and exit constraints.

Pipe experiment_replay --routes through this offline diagnostic (or use its
saved JSONL). No bag decoding, simulator API, independent poses or policy
actions in this stage. Evidence here is not a record of actual dispatch.
"""
from collections import Counter, defaultdict
from itertools import combinations
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Record

import numpy as np

from peer_keepout import state_fresh
from tools.exp04 import replay
from tools.exp03.resource_leasing import ROBOTS
from .coordinator import Coordinator, Task
from .experiment_replay import ARCHIVE
from .geometry import conflict


def grids(case, records, robot_rows):
    """Rebuild only the local occupancy inputs needed to check waiting points."""
    decision, = records['traditional_real_decision']
    seq = decision['decision_id']
    with np.load(case/f'controller/policy-trace/{seq:04d}.npz') as trace:
        central = dict(decision['observed_state_and_candidates']['map'],
                       cells=trace['received_shared_cells'])
        sources = replay._index(records,'local_navigation_grid')
        own = {r:replay._own_grid(trace,r,sources[r]) for r in ROBOTS}
    if {r['id']:r['pose'] for r in decision['observed_state_and_candidates']['robots']} != {
            r['id']:r['pose'] for r in robot_rows}:
        raise ValueError('Historical pose does not match the route receipt')
    transforms = {r:sources[r]['local_from_shared'] for r in ROBOTS}
    maps = own
    if records['active_route_guard_snapshot']:
        starts = [(-tx,-ty,0.) for tx,ty,_ in transforms.values()]
        maps = {r:replay.robot_navigation_map(list(own.values()),starts,i,replay.merge_maps)
                for i,r in enumerate(ROBOTS)}
    local = {r:replay._project(maps[r],transforms[r],central) for r in ROBOTS}
    return central,local


def screen(stream):
    cases = defaultdict(dict)
    decisions = Counter()
    for row in map(json.loads,stream):
        if 'case' not in row or 'selected' not in row:
            continue
        decisions[row['case']] += 1
        routes = {**row['active'],**row['selected']}
        if any((hit := conflict(routes[a],routes[b])) and hit['bounds']
               for a,b in combinations(routes,2) if a in row['selected'] or b in row['selected']):
            cases[row['case']][row['decision_id']] = row
    result = []
    for name, selected in cases.items():
        path = ARCHIVE/name
        packets = {row['sequence']:row for row in map(json.loads,(path/'peer-keepout.jsonl').open())}
        actions = json.loads((ARCHIVE/'audit'/f'{name}.json').read_text())['actions']
        for events in replay._decisions(path):
            idx = events['rl_joint_action'][0]['decision_id']
            if idx not in selected:
                continue
            row = selected[idx]
            now = row['sim']
            version = row['map_version']
            central, local = grids(path,events,row['robots'])
            sequence, = {e['peer_sequence'] for e in events['gz01_peer_routing_mask']}
            robots = {r['id']:Record(**r,stamp=r['pose_stamp'],token=r['task_token'])
                      for r in row['robots']}
            allocator = Record(robots=robots, apply=None, map=central, decision_id=idx)
            logged = []
            node = Record(allocator=allocator, now=lambda:now, record=logged.append,
                          peer_keepout_state=packets[sequence])
            peer = None
            for variant in ('C1','C2'):
                c = Coordinator(node,None,0,variant,None,state_fresh)
                c.grids = local
                for e in events['gz01_seed_connection']:
                    c.observe(e)
                for r in row['active']:
                    robot = robots[r]
                    a = actions[robot.action_uuid]
                    c.tasks[r,robot.token] = Task(r,robot.token,robot.target,a['decision_id'],version,
                        a['request_g'],request_g=a['request_g'],uuid=robot.action_uuid,
                        accepted_g=a['response_g'])
                peer = c.peer(now)
                decisions_here = {r:('dispatch',None) for r in row['selected']}
                chosen = c.schedule(dict(decision_id=idx,map_version=version),
                                    row['selected'],row['active'],peer,decisions_here)
                evidence = [e for e in logged if e['kind']=='exp08_solve' and e['coordination_variant']==variant]
                result.append(dict(case=name,g=now,variant=variant,fresh=bool(peer),
                    committed=list(row['active']),decision=decisions_here,
                    proposed_order=chosen.order if chosen else None,
                    solver_status=[e['solution']['reason'] for e in evidence],
                    solver_wall_s=[e['solution']['elapsed_wall_s'] for e in evidence],
                    parking=[e['parking'] for e in evidence]))
    return dict(decisions=decisions,checks=result,
                scope='Historical observed paths and standing positions only. No navigation or measured passage.')


if __name__ == '__main__':
    print(json.dumps(screen(sys.stdin), allow_nan=False, indent=2))
