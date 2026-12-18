"""Offline F0 replay of V4 room decisions. Run via net01/ros-python.sh.

The recorded policy input supplies the central grid, own grids, task state and
history. Route-only seed cells and the active plan identities are HQ receipts.
The candidate list, masks, selector and plan vetoes are computed afresh.
"""
import argparse
from array import array
from collections import defaultdict
from contextlib import closing
from dataclasses import dataclass
import json
from pathlib import Path
import sqlite3

import numpy as np
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.serialization import deserialize_message
from active_route_guard import remaining_plan
from candidate_clearance import candidate_costmap_scope
from multi_robot_exploration.allocation import Allocator, route_prefix, route_separation
from multi_robot_exploration.joint import _base_slot_mask, choice_to_slot, slot_mask
from multi_robot_exploration.observations import project_local_navigation
from nav2_goal_guard import costmap_floor_cell
from peer_keepout import route_blocked, target_allowed
from room_coordination import route_admission
from room_coordination.plain_selector import select_joint
from shared_navigation_map import ROBOTS, MAX_SOURCE_AGE_SIM_S, robot_navigation_map, stamp
from workspace.src.merge_map.merge_map.merge_map import merge_maps


class RoomAllocator(Allocator):
    pass


route_admission.install_allocator(RoomAllocator)


def observe(allocator):
    with candidate_costmap_scope(.25):
        return dict(allocator.get_observation(), joint_assignment_rule='maximum-participation-v1')


def _require(condition, context):
    if not condition:
        raise ValueError(f'Inconsistent or missing replay evidence: {context}')


def _decisions(case):
    # Keep only the receipts and controls belonging to this allocation.
    fields = {'gz01_common_execution_bound', 'gz01_peer_routing_mask', 'gz01_seed_connection',
              'local_navigation_grid', 'shared_navigation_grid', 'active_route_guard_snapshot',
              'active_route_guard_candidate', 'room_plain_selector_action',
              'traditional_real_decision', 'rl_joint_action', 'action_rejected'}
    current = defaultdict(list)
    with (case / 'controller/allocation-events.jsonl').open() as stream:
        for line in stream:
            if not line.startswith('{"kind": '):
                continue
            kind = line.split('"', 4)[3]
            if kind not in fields:
                continue
            event = json.loads(line)
            if kind == 'gz01_common_execution_bound':
                contract = event
            elif kind == 'action_rejected':
                _require(False, 'unexpected rejected action could change failed-goal history')
            else:
                current[kind].append(event)
                if kind == 'rl_joint_action':
                    current['contract'] = contract
                    yield current
                    current = defaultdict(list)
    _require(not current, 'partial decision at end of file')


def _plans(case, wanted):
    """The HQ snapshot identifies exactly which Nav2 plan was in use."""
    plans = {}
    topics = tuple(f'/{robot}/plan' for robot in ROBOTS)
    for path in (case / 'bag').glob('*.db3'):
        with closing(sqlite3.connect(f'file:{path}?mode=ro&immutable=1', uri=True)) as db:
            for topic, data in db.execute(
                    'SELECT t.name, m.data FROM topics t JOIN messages m ON t.id=m.topic_id '
                    'WHERE t.name IN (?,?,?)', topics):
                plan = deserialize_message(data, NavPath)
                t = plan.header.stamp
                key = topic.split('/')[1], t.sec * 10**9 + t.nanosec
                if key in wanted:
                    points = tuple((p.pose.position.x, p.pose.position.y) for p in plan.poses)
                    _require(plan.header.frame_id == 'map' and points and
                             plans.get(key, points) == points, ('plan', key))
                    plans[key] = points
    _require(wanted == plans.keys(), ('missing active plans', wanted - plans.keys()))
    return plans


def _own_grid(trace, robot, record):
    """Only the axis-aligned, static-TF profile recorded by these runs."""
    prefix = robot + '_local_'
    cells = trace[prefix + 'cells']
    origin = trace[prefix + 'origin'].tolist()
    t = trace[prefix + 'header_stamp'].tolist()
    _require([*origin, 0.] == record['origin'] and list(cells.shape) == record['shape']
             and float(trace[prefix + 'resolution']) == record['resolution']
             and t == [record['map_stamp']['sec'], record['map_stamp']['nanosec']]
             and record['local_from_shared'][2] == 0.
             and record['tf_stamp'] == dict(sec=0, nanosec=0), ('local projection', robot))
    grid = OccupancyGrid()
    grid.header.frame_id = record['frame']
    grid.header.stamp.sec, grid.header.stamp.nanosec = t
    grid.info.origin.position.x, grid.info.origin.position.y = origin
    grid.info.origin.orientation.w = 1.
    grid.info.height, grid.info.width = cells.shape
    grid.info.resolution = record['resolution']
    grid.data = array('b', cells.tobytes())
    return grid


def _project(grid, transform, shared):
    info = grid.info
    p = info.origin.position
    return project_local_navigation(np.asarray(grid.data).reshape(info.height, info.width),
                                    info.resolution, (p.x, p.y, 0.), transform, shared)


def _index(events, kind):
    rows = {x['robot']: x for x in events[kind]}
    _require(len(events[kind]) == len(rows) == len(ROBOTS), kind)
    return rows


@dataclass
class Snapshot:
    case: Path
    decision: dict
    trace: dict
    events: dict
    shared: bool
    central: dict
    own: dict
    navigation: dict
    transforms: dict
    local: dict
    peer: dict
    paths: dict

    def allocator(self):
        # The comparison adapter may compile a variant onto this class.
        class DecisionAllocator(RoomAllocator):
            pass

        state = self.decision['observed_state_and_candidates']
        contract = self.events['contract']
        now = state['sim_stamp']
        seeds = _index(self.events, 'gz01_seed_connection')
        receipts = _index(self.events, 'gz01_peer_routing_mask')

        def seed(robot, *args, routing_shared_cells):
            # Closed-loop costmap and source-time TF decisions are held fixed
            # across L5 arms. Never clear the central map or target lattice.
            record = seeds[robot]
            for cell in record.get('self_body_excluded_cells', ()):
                routing_shared_cells[tuple(cell)] = 0
            return tuple(map(tuple, record.get('connection_cells') or ()))

        def peer_mask(robot, shared):
            mask = route_blocked(robot, shared, self.peer, now)
            _require(mask.sum() == receipts[robot]['blocked_cells'], ('peer mask', robot))
            return mask

        def valid(robot, x, y):
            if not target_allowed(robot, (x, y), self.peer, now):
                return False
            tx, ty, _ = self.transforms[robot]
            xy = x + tx, y + ty
            own = costmap_floor_cell(self.own[robot], *xy)
            if not self.shared:
                return own == 0
            grid = self.navigation[robot]
            return (0 <= now - stamp(grid) <= MAX_SOURCE_AGE_SIM_S
                    and costmap_floor_cell(grid, *xy) == 0 and own != 100)

        def admit(candidate, route):
            prefix = route_prefix(route, allocator.initial_route_conflicts[0])
            distances = {r: route_separation(prefix, path) for r, path in self.paths.items()}
            allowed = min(distances.values()) >= allocator.initial_route_conflicts[1]
            allocator.route_checks.append((candidate['robot'], list(candidate['position']),
                                           distances, allowed))
            return allowed

        allocator = DecisionAllocator(candidate_mode='rl04_approach_v2',
            local_goal_valid=valid, seed_connection=seed,
            local_navigation_grid=lambda robot, shared: self.local[robot],
            navigation_path_budget_m=23.4, navigation_goal_tolerance_m=contract['task_end_tolerance_m'])
        allocator.goal_separation_m = contract['goal_separation_m']
        allocator.initial_route_conflicts = tuple(contract['initial_route_limits'])
        allocator.idle_body_goal_clearance_m = contract['guard_centre_separation_m'] + allocator.navigation_goal_tolerance_m
        allocator.self_body_route_exclusion = allocator.planner_goal_admissibility = True
        allocator.room_coordination_active = lambda: self.shared
        allocator.peer_goal_valid = lambda r, xy: target_allowed(r, xy, self.peer, now)
        allocator.peer_routing_mask = peer_mask
        allocator.route_checks = []
        allocator.active_route_guard = lambda: admit if self.paths else None
        allocator.now = now
        allocator.decision_id = state['decision_id'] - 1
        allocator.map = self.central.copy()
        allocator.map_version = self.central['version']
        allocator.halted = state['halted']
        for row in state['robots']:
            robot = allocator.robots[row['id']]
            for key in ('pose', 'velocity', 'state', 'target', 'last_status', 'last_success',
                        'condition', 'cancel_requested'):
                setattr(robot, key, row[key])
            robot.stamp, robot.token, robot.uuid = row['pose_stamp'], row['task_token'], row['action_uuid']
            if row['goal_duration_s'] is not None:
                robot.started = now - row['goal_duration_s']
        allocator.history = list(state['history'])
        for event in allocator.history:
            if event['status'] == 'succeeded':
                allocator.visited.append(event['target'])
            # Only a real terminal already present in this snapshot can
            # contribute a progress-guard cancellation to the failed list.
            elif (event['status'] in ('aborted', 'rejected', 'invalid_local_goal')
                  or event['status'] == 'canceled' and
                  (event['robot'], event['token'], event['uuid']) in self.events['stall_failures']):
                allocator.failed[event['robot']].append(event['target'])
        return allocator


def _snapshot(case, events, peers, publications, plans):
    decision, = events['traditional_real_decision']
    state = decision['observed_state_and_candidates']
    seq = decision['sequence']
    with np.load(case / f'controller/policy-trace/{seq:04d}.npz') as source:
        trace = dict(source)
    central = dict(state['map'], cells=trace['received_shared_cells'])
    central['cells'].flags.writeable = False
    _require(np.array_equal(central['origin'], trace['received_origin'])
             and central['resolution'] == trace['received_resolution'], 'central grid')
    receipts = _index(events, 'gz01_peer_routing_mask')
    sequence, = {x['peer_sequence'] for x in receipts.values()}
    peer = peers[sequence]
    rows = _index(events, 'local_navigation_grid')
    transforms = {r: rows[r]['local_from_shared'] for r in ROBOTS}
    own = {r: _own_grid(trace, r, rows[r]) for r in ROBOTS}
    navigation = own.copy()
    shared = bool(events['active_route_guard_snapshot'])
    paths = {}
    if shared:
        # A fused timestamp is the minimum of three stamps and is often
        # ambiguous. Bind the publication to the full triple, then re-fuse
        # using the production receiver lattice, never the central ROI.
        sources = {r: stamp(own[r]) for r in ROBOTS}
        poses = [(-tx, -ty, 0.) for tx, ty, _ in transforms.values()]
        records = _index(events, 'shared_navigation_grid')
        for i, r in enumerate(ROBOTS):
            record = records[r]
            publication, = [p for p in publications[record['source'], record['map_stamp']]
                            if p['source_stamps'] == sources]
            grid = robot_navigation_map(list(own.values()), poses, i, merge_maps)
            p = grid.info.origin.position
            _require(record['local_from_shared'] == transforms[r]
                     and record['shape'] == [grid.info.height, grid.info.width]
                     and [p.x, p.y] == publication['origin'] and stamp(grid) == record['map_stamp']
                     and record['resolution'] == grid.info.resolution, (case, seq, r, 'fusion'))
            navigation[r] = grid
        snapshot, = events['active_route_guard_snapshot']
        for r, owner in snapshot['plans'].items():
            row, = [x for x in state['robots'] if x['id'] == r]
            _require(row['state'] == 'active' and row['action_uuid'] == owner['uuid']
                     and row['task_token'] == owner['token'], ('plan owner', r))
            tx, ty, _ = transforms[r]
            points = plans[r, owner['plan_sim_ns']]
            common = tuple((x - tx, y - ty) for x, y in points)
            paths[r] = remaining_plan(common, tuple(row['pose'][:2]))
            _require(len(paths[r]) == owner['remaining_points'], ('remaining plan', r))
    local = {r: _project(navigation[r], transforms[r], central) for r in ROBOTS}
    for r in ROBOTS:
        if shared:
            _require((local[r] == 0).sum() == records[r]['known_free_cells'], (case, seq, r, 'projection'))
        _require(rows[r]['shared_version'] == central['version']
                 and rows[r]['shared_stamp'] == central['stamp']
                 and receipts[r]['decision_id'] == seq and receipts[r]['peer_generated_sim'] == peer['generated_sim']
                 and receipts[r]['sim'] == state['sim_stamp'], ('receipt', seq, r))
        local[r].flags.writeable = False
    return Snapshot(case, decision, trace, events, shared, central, own, navigation,
                    transforms, local, peer, paths)


def iter_snapshots(case):
    """Yield one policy receipt at a time. Each s.allocator() is independent."""
    case = Path(case)
    batches = list(_decisions(case))
    wanted = {(robot, plan['plan_sim_ns']) for batch in batches
              for snap in batch['active_route_guard_snapshot'] for robot, plan in snap['plans'].items()}
    plans = _plans(case, wanted)
    sequences = {x['peer_sequence'] for b in batches for x in b['gz01_peer_routing_mask']}
    with (case / 'peer-keepout.jsonl').open() as stream:
        peers = {row['sequence']: row for row in map(json.loads, stream) if row['sequence'] in sequences}
    publications = defaultdict(list)
    with (case / 'shared-navigation-map-publication.jsonl').open() as stream:
        for row in map(json.loads, stream):
            if row.get('phase') == 'shared_navigation':
                publications[row['topic'], row['map_stamp']].append(row)
    _require(len(batches) == len(list((case / 'controller/policy-trace').glob('*.npz'))) > 0,
             (case, 'trace length'))
    progress = json.loads((case / 'controller/nav-progress-guard.json').read_text())
    stalled = {(x['robot'], x['token'], x['uuid']) for x in progress['events']
               if x['kind'] == 'stall_failed_target_after_real_canceled'}
    for events in batches:
        events['stall_failures'] = stalled
        yield _snapshot(case, events, peers, publications, plans)


def verify(snapshot, *, allocator=None, observation=None):
    """Require exact equality of the entire recorded observation and joint decision."""
    from diagnose import observed_row
    from multi_robot_exploration.ppo import encode
    if allocator is None:
        allocator = snapshot.allocator()
    if observation is None:
        observation = observe(allocator)
    d = snapshot.decision
    original = d['observed_state_and_candidates']
    replayed = observed_row(observation)
    differences = [field for field in sorted(original.keys() | replayed.keys())
                   if field not in replayed or field not in original or original[field] != replayed[field]]
    context = snapshot.case.name, d['decision_id']
    _require(not differences, (*context, 'observation', differences))
    checks = [(x['robot'], x['target'], x['separation_by_peer_m'], x['admitted'])
              for x in snapshot.events['active_route_guard_candidate']]
    _require(allocator.route_checks == checks, (*context, 'active route checks'))
    action, utility, legal = select_joint(observation)
    selector, = snapshot.events['room_plain_selector_action']
    choices = action.choices
    _require(list(choices) == d['choices'] == d['raw_choices'] == selector['choices']
             and utility == selector['utility_m2_per_sim_s'] and legal == selector['legal_joint_assignments'],
             (*context, 'joint selection'))
    masks = np.stack([slot_mask(observation, i, choices[:i]) for i in range(3)])
    base = np.stack([_base_slot_mask(observation, i, choices[:i]) for i in range(3)])
    _require(np.array_equal(snapshot.trace['slots'], [choice_to_slot(c) for c in choices])
             and np.array_equal(snapshot.trace['conditional_masks'], masks)
             and np.array_equal(d['original_conditional_masks'], base)
             and np.array_equal(d['actual_conditional_masks'], masks), (*context, 'masks'))
    _require(np.array_equal(encode(observation), snapshot.trace['encoded_inputs']), (*context, 'encoding'))
    dispatch, = snapshot.events['rl_joint_action']
    candidates = observation['candidates']
    return dict(case=snapshot.case.name, decision_id=d['decision_id'], sim=observation['sim_stamp'],
                shared=snapshot.shared, candidates=len(candidates), valid_counts=list(observation['valid_counts']),
                approach=sum(x['kind'] == 'approach' for x in candidates), active_plans=len(snapshot.paths),
                route_checks=len(checks), route_vetoes=sum(not x[-1] for x in checks),
                legal_joint_assignments=legal, utility=utility, choices=choices,
                historical_dispatch_choices=dispatch.get('dispatch_choices'), exact=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    args = parser.parse_args()
    for case in args.cases:
        for snapshot in iter_snapshots(case):
            print(json.dumps(verify(snapshot), allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
