"""Order already admissible Waffle tasks on a measured physical passage.

One contested component can be managed at once. In a three-robot team any
two competing pairs share at least one participant. Uninvolved traffic may
continue outside the protected route. The allocator and Nav2 always own the
task token and the real request UUID respectively.
"""
from dataclasses import dataclass, field
from itertools import combinations
import json
import math
import os

from tools.exp03.resource_leasing import ROBOTS, MONITOR_PERIOD_S, CLEAR_SAMPLES, NAV_RADIUS_M
from .execution import may_grant, action_closed, advance_clear, may_clear_once
from .explore_config import (BUDGET, VERSION, PERMIT_TOPIC, BODY, STOP_TRAVEL, ENVELOPE,
                             MAX_PLAN_AGE, MAX_SAMPLE_AGE, MAX_WAIT, GOAL_TOLERANCE, PARK_CLEARANCE)
from .geometry import gap, beyond, conflict, crossing_sides, touches, path_distance
from .solver import solve


@dataclass
class Task:
    robot: str
    token: int
    target: tuple
    decision_id: int
    map_version: int
    created_g: float
    submit_decision_id: int | None = None
    request_g: float | None = None
    uuid: str | None = None
    registered: bool = False
    response: str | None = None
    response_ack: bool = False
    accepted: str | None = None
    accepted_g: float | None = None
    raw_status: int | None = None
    result_ack: str | None = None
    terminal: str | None = None
    terminal_g: float | None = None
    route: tuple = ()
    route_g: float | None = None

    def fields(self):
        return dict(robot=self.robot, token=self.token, uuid=self.uuid, decision_id=self.decision_id,
                    map_version=self.map_version, submit_decision_id=self.submit_decision_id,
                    target=self.target)

    def closed(self, state, handles):
        return action_closed(accepted=self.accepted if self.accepted_g is not None else None,
                             uuid=self.uuid, raw_status=self.raw_status, terminal=self.terminal,
                             result_ack=self.result_ack, handle_free=self.robot not in handles,
                             idle=state.state == 'idle' and state.token == self.token)

    def live(self, state):
        return bool(self.uuid and self.accepted_g is not None and self.terminal is None
                    and state.state == 'active' and state.token == self.token and state.uuid == self.uuid
                    and not state.cancel_requested and state.target == self.target)


@dataclass
class Passage:
    resource: str
    bounds: tuple
    participants: dict
    order: list
    waiting: list = field(default_factory=list)
    lease: "Lease | None" = None
    prior: str | None = None


@dataclass
class Lease:
    lease_id: str
    task: Task
    issued_g: float
    entry_side: str
    exit_side: str
    bound: bool = False
    entry: dict | None = None
    clear: list = field(default_factory=list)
    continued: bool = False
    last_peer: int = -1


def stationary(robot):
    if robot.velocity is None:
        return False
    vx, vy, omega = robot.velocity
    return math.hypot(vx,vy) <= .02 and abs(omega) <= .08


def sample(box, robot, state):
    xy = state['poses'][robot]
    return dict(peer_sequence=state['sequence'], generated_g=state['generated_sim'],
                odom_g=state['odom_stamps'][robot], correction_g=state['correction_stamps'][robot],
                xy=xy, footprint_gap_m=gap(box,xy),
                occupied_by=[r for r in ROBOTS if gap(box,state['poses'][r]) <= 0.])


def poses_fresh(state, now):
    """Existing peer health plus the tighter, source-stamped release envelope."""
    return (state is not None and state['ready']
            and state['time_contract'] == 'peer-e2e-time-sim-business-v1'
            and state['odom_receipt_clock_basis'] == 'ros-sim-v1'
            and 0 <= now-state['generated_sim'] <= MAX_SAMPLE_AGE+1.e-8
            and all(0 <= now-state['odom_stamps'][r] <= MAX_SAMPLE_AGE+1.e-8
                    and -.30 <= now-state['correction_stamps'][r] <= .45
                    and all(map(math.isfinite,state['poses'][r])) for r in ROBOTS))


def wait_cells(map_data, local, xy, exclusions):
    """Same C0 received lattice and exact, source-time own-body exemption."""
    ox, oy = map_data['origin']
    res = map_data['resolution']
    i,j = math.floor((xy[1]-oy)/res),math.floor((xy[0]-ox)/res)
    h,w = local.shape
    if not (0 <= i < h and 0 <= j < w):
        return dict(known=False, cell=(i,j), reason='outside')
    shared, navigation = int(map_data['cells'][i,j]), int(local[i,j])
    own = (shared == 100 and (i,j) in exclusions and navigation >= 0)
    return dict(known=bool((shared == 0 and navigation == 0) or own),cell=(i,j),
                shared=shared, navigation=navigation, approved_self_exclusion=own)


def capture_routes(allocator, routes, grids):
    """Observe the local predecessor chain at the original C0 route gate.

    Asking for predecessors when there is no peer plan changes storage only.
    Keep every existing C0 denial and never feed it back as accepted.
    """
    original = allocator.active_route_guard
    observe = allocator.get_observation

    def snapshot(*args, **kwargs):
        # Preserve shared_navigation_map's live switch from own to fused grids.
        # Capture the exact projected arrays read by this observation only.
        grids.clear()
        local_grid = allocator.local_navigation_grid

        def capture(robot, shared):
            grid = local_grid(robot,shared)
            if grid is not None:
                grids[robot] = grid
            return grid
        allocator.local_navigation_grid = capture
        try:
            return observe(*args,**kwargs)
        finally:
            allocator.local_navigation_grid = local_grid

    allocator.get_observation = snapshot

    def prepare():
        routes.clear()
        guard = original()

        def admit(candidate, route):
            allowed = guard is None or guard(candidate, route)
            routes[candidate['robot'],tuple(candidate['position'])] = (
                tuple(tuple(map(float,p)) for p in route), bool(allowed))
            return allowed

        return admit
    allocator.active_route_guard = prepare


def verified_plan(node, action, row):
    """Use the original EXP-02 endpoint/stamp/UUID association and stamped TF."""
    from rclpy.time import Time
    from tf2_ros import TransformException

    if (not action.uuid or row['associated_request_uuid'] != action.uuid
            or row['association'] != 'frame_stamp_endpoint' or not row['points']
            or row['plan_g'] < action.request_g or action.terminal is not None):
        return ()
    try:
        tf = node.tf[action.robot].lookup_transform(
            'merge_map', row['frame'], Time(nanoseconds=round(row['plan_g'] * 1e9))).transform
    except TransformException:
        return ()
    q, t = tf.rotation, tf.translation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    points = tuple((t.x+c*x-s*y, t.y+s*x+c*y) for x,y in row['points'])
    return points if all(math.isfinite(v) for p in points for v in p) else ()


def queued_path(allocator, robot, state, target, peers):
    """Reconstruct a fresh route to the unchanged pending goal, using local receipts.

    Reapply the original costmap, start bridge, peer mask, path budget,
    endpoint and in-flight separation checks. No second policy call.
    """
    from candidate_clearance import candidate_costmap_scope, circular_costmap
    from multi_robot_exploration.allocation import distances, grid_route, route_prefix, route_separation

    if not allocator.local_goal_valid(robot,*target):
        return None, 'target_no_longer_valid'
    if any(math.dist(q,target)<.2 for q in (*allocator.visited,*allocator.failed[robot])):
        return None, 'visited_or_failed_while_queued'
    for r, other in allocator.robots.items():
        if r == robot:
            continue
        if other.target is not None and math.dist(other.target,target) < allocator.goal_separation_m:
            return None, 'assigned_endpoint'
        if (other.state == 'idle' and math.dist(other.pose[:2],target) < allocator.idle_body_goal_clearance_m):
            return None, 'idle_endpoint'
    m = allocator.map
    local = allocator.local_navigation_grid(robot,m)
    if local is None:
        return None, 'local_grid_unavailable'
    h,w = local.shape
    ox,oy = m['origin']
    res = m['resolution']

    def cell(point):
        return math.floor((point[1]-oy)/res), math.floor((point[0]-ox)/res)

    seed, goal = cell(state.pose), cell(target)
    if not all(0 <= i < h and 0 <= j < w for i,j in (seed,goal)):
        return None, 'position_outside_grid'
    shared = m['cells'].copy()
    original = circular_costmap(shared,w,h,res,.25)
    grid = circular_costmap(local,w,h,res,.25)
    if grid[goal] != 0 or original[goal] != 0 or local[goal] != 0:
        return None, 'unknown_or_blocked_endpoint'
    with candidate_costmap_scope(.25):
        connection = allocator.seed_connection(robot,m,local,original,grid,seed,
                                               routing_shared_cells=shared) or ()
    common = circular_costmap(shared,w,h,res,.25)
    free = (grid == 0) & (common == 0)
    for i,j in connection:
        if local[i,j] == 0 and shared[i,j] == 0:
            free[i,j] = True
    free[seed] = True
    free &= ~allocator.peer_routing_mask(robot,m)
    if not free[seed]:
        return None, 'peer_at_seed'
    costs, parents = distances(~free, seed, res, return_predecessors=True)
    if goal not in costs or costs[goal] > allocator.navigation_path_budget_m:
        return None, 'no_fresh_route'
    path = grid_route(goal,seed,parents,w,res,(ox,oy),state.pose)
    prefix_length, separation = allocator.initial_route_conflicts
    if any(route_separation(route_prefix(path,prefix_length),plan) < separation
           for plan in peers.values()):
        return None, 'inflight_conflict'
    return tuple(tuple(map(float,p)) for p in path), None


class Coordinator:
    def __init__(self, node, startup, session, variant, publish, state_fresh):
        self.node, self.startup = node, startup
        self.allocator = node.allocator
        self.session, self.variant = session, variant
        self.publish, self.state_fresh = publish, state_fresh
        self.tasks, self.routes, self.grids, self.exclusions = {}, {}, {}, {}
        self.wait_edges, self.withdrawals, self.rejections, self.deferred = {}, {}, {}, {}
        self.passage = None
        self.seq = 0
        self.closed = False
        self.dispatch_choices = None
        self.original_apply = self.allocator.apply

    def log(self, kind, **fields):
        self.node.record(dict(kind='exp08_'+kind, sim=self.node.now(),
                              session_id=self.session, coordination_variant=self.variant, **fields))

    def lease_event(self, kind, **fields):
        p = self.passage
        lease = p.lease
        self.log(kind, **lease.task.fields(), lease_id=lease.lease_id, resource=p.resource,
                 bounds=p.bounds, entry_side=lease.entry_side, exit_side=lease.exit_side, **fields)

    def live_window(self, now):
        clock = self.startup.contract
        return (not self.closed and not self.allocator.halted and not self.startup.failure
                and clock['first_decision_ns'] <= round(now*1e9) < clock['decision_permission_end_ns'])

    def peer(self, now):
        state = self.node.peer_keepout_state
        if not poses_fresh(state,now) or not self.state_fresh(state,now):
            return None
        for r in ROBOTS:
            native = self.state(r)
            if (native.pose is None or not 0 <= now-native.stamp <= MAX_SAMPLE_AGE+1e-8
                    or not math.dist(native.pose[:2],state['poses'][r]) <= BODY-NAV_RADIUS_M):
                return None
        return state

    def state(self, robot):
        return self.allocator.robots[robot]

    def resolve(self, robot):
        return self.tasks.get((robot,self.state(robot).token))

    def observe_after(self, original):
        def record(row):
            if row['kind'] == 'rl_joint_action':
                row = dict(row, dispatch_choices=self.dispatch_choices)
            result = original(row)
            with self.node.lock:
                self.observe(row)
            return result
        return record

    def observe(self, row):
        kind = row['kind']
        if self.closed:
            return
        if kind == 'allocator_halted':
            self.close(row['reason'])
            return
        if kind == 'gz01_peer_state_received':
            self.monitor()
            return
        if kind == 'gz01_seed_connection':
            self.exclusions[row['robot']] = (row['decision_id'], set(
                map(tuple,row.get('self_body_excluded_cells',()))))
        if kind == 'gz01_seed_connection' and row['reason']=='peer_guard_at_seed':
            r = row['robot']
            xy = self.state(r).pose[:2]
            m = self.allocator.map
            step = m['resolution']
            center = tuple(origin + (math.floor((v-origin)/step)+.5)*step
                           for v,origin in zip(xy,m['origin']))
            peers = {name:state.pose[:2] for name,state in self.allocator.robots.items()
                     if name != r and state.pose}
            self.rejections[r] = (row['decision_id'],row['reason'],
                [name for name,p in peers.items() if math.dist(xy,p)<.55
                 or math.dist(center,p)<.55+step/math.sqrt(2)])
            return
        if kind == 'wait':
            robot = row['robot']
            decision = self.allocator.decision_id
            refusal = self.rejections.get(robot)
            peers = []
            if robot in self.deferred:
                cause = 'coordination_defer'
            elif refusal and refusal[0] == decision:
                cause,peers = refusal[1:]
            elif any(r == robot for r,_ in self.routes) and not any(
                    ok for (r,_),(_,ok) in self.routes.items() if r == robot):
                cause = 'all_inflight_candidates_denied'
            else:
                cause = 'no_legal_choice'
            self.log('blocked', decision_id=decision,robot=robot, reason=cause, nearby=peers,
                     condition=row['condition'], coordination_reason=self.deferred.get(robot),
                     independent_retreat_authorized=False)
            return
        if kind == 'goal_reserved':
            r,t = row['robot'],row['token']
            self.tasks[r,t] = Task(r,t,tuple(row['target']),row['decision_id'],
                                   self.allocator.map_version,row['sim'])
            return
        if kind not in ('rl_actual_nav2_goal_request','a0_safety_ack','rl_actual_nav2_goal_response',
                        'goal_accepted','rl_actual_nav2_goal_result','goal_terminal','exp02_nav2_plan'):
            return
        token = row['owner_token'] if kind == 'exp02_nav2_plan' else row.get('token')
        task = self.tasks.get((row.get('robot'), token))
        if task is None:
            return
        if kind == 'rl_actual_nav2_goal_request':
            task.uuid = row['request_uuid']
            task.request_g = row['sim']
            task.submit_decision_id = row['decision_id']
        elif kind == 'a0_safety_ack':
            ack = row['safety_ack']
            if (ack['session_id'] != self.session or ack['token'] != task.token or
                    ack['robot'] != int(task.robot[2:]) or ack['uuid'] != task.uuid
                    or row['request_uuid'] != task.uuid or not ack['ok'] or row['not_dispatched']):
                return
            if ack['kind'] == 'request':
                task.registered = ack.get('registered') is True
            if ack['kind'] == 'response':
                task.response_ack = ack.get('event_observed') is True
            if ack['kind'] == 'result' and ack.get('event_observed'):
                task.result_ack = task.uuid
        elif kind == 'rl_actual_nav2_goal_response':
            if row['request_uuid'] == task.uuid and row['accepted']:
                task.response = row['accepted_uuid']
        elif kind == 'goal_accepted':
            task.accepted = row['uuid']
        elif kind == 'rl_actual_nav2_goal_result' and row['request_uuid'] == task.uuid:
            task.raw_status = row['raw_status']
        elif kind == 'goal_terminal' and (row['uuid'] == task.uuid or
                                      (row['uuid'] is None and task.accepted_g is None)):
            task.terminal,task.terminal_g = row['status'],self.node.now()
            if self.passage and self.passage.lease and self.passage.lease.task is task:
                self.lease_event('terminal', terminal=task.terminal, raw_status=task.raw_status,
                                 terminal_g=task.terminal_g, result_ack=task.result_ack)
            self.heartbeat()
        elif kind == 'exp02_nav2_plan' and (task.route_g is None or row['plan_g'] >= task.route_g):
            task.route = verified_plan(self.node,task,row)
            task.route_g = row['plan_g']
        if (task.accepted_g is None and task.registered and task.response_ack
                and task.uuid and task.response == task.accepted == task.uuid):
            task.accepted_g = self.node.now()
            if self.passage and self.passage.lease and self.passage.lease.task is task:
                self.bind()
            self.heartbeat()

    def bind(self):
        lease = self.passage.lease
        if not lease.bound and lease.task.accepted_g is not None:
            self.lease_event('bind', accepted_g=lease.task.accepted_g, a0_registered=True)
            lease.bound = True

    def active_paths(self, now):
        """Return measured remaining peer routes and unresolved owners separately."""
        from active_route_guard import remaining_plan
        paths, unknown = {}, []
        queued = self.passage.waiting if self.passage else []
        for robot,state in self.allocator.robots.items():
            if state.state == 'idle':
                continue
            task = self.resolve(robot)
            if task in queued:
                continue
            if (not task or not task.live(state) or not task.route or
                    not 0 <= now-task.route_g <= MAX_PLAN_AGE or not 0 <= now-state.stamp <= MAX_PLAN_AGE):
                unknown.append(robot)
                continue
            paths[robot] = remaining_plan(task.route,state.pose[:2])
        return paths, unknown

    def waiting_position(self, robot, peer, order, routes):
        grid = self.grids.get(robot)
        if grid is None:
            return dict(known=False, reason='no_navigation_grid')
        seq, excluded = self.exclusions.get(robot,(None,()))
        if seq != self.allocator.decision_id:
            excluded = ()
        m = self.allocator.map
        points = (self.state(robot).pose[:2],peer['poses'][robot])
        cells = [wait_cells(m,grid,xy,excluded) for xy in points]
        minimum = min(path_distance(xy,routes[u]) for u in order for xy in points)
        return dict(known=all(r['known'] for r in cells), cells=cells, points=points,
                    map_stamp=m['stamp'], minimum_separation_m=minimum,
                    required_m=PARK_CLEARANCE, stationary=stationary(self.state(robot)))

    def schedule(self, obs, intents, active, peer, decisions):
        """Make the first provably executable component. Other conflicts wait."""
        routes = {**active, **intents}
        conflicts = []
        for left,right in combinations(routes,2):
            if left in active and right in active:
                continue  # no authority over an earlier commitment
            check = conflict(routes[left],routes[right])
            if not check:
                continue
            self.log('interference', decision_id=obs['decision_id'], map_version=obs['map_version'],
                     robots=[left,right], in_flight=[r for r in (left,right) if r in active], **check)
            if check['bounds']:
                conflicts.append((left,right,check))
            elif check['reason'] != 'stopping_envelopes_only':
                # No proven waiting area or exit. Keep the incumbent moving.
                # New simultaneous requests need an executable ordering first.
                for r in (left,right):
                    if r in intents:
                        decisions[r] = ('defer', check['reason'])
        if not conflicts:
            return None
        conflicts.sort(key=lambda row:(row[0] not in active, row[2]['minimum_m']))
        selected = None
        for left,right,screen in conflicts:
            if selected:
                for r in (left,right):
                    if r in intents and r not in selected.order:
                        decisions[r] = ('defer','another_contested_component')
                continue
            box = screen['bounds']
            participants = {}
            conflict_reason = None
            for r,route in routes.items():
                if r not in (left,right) and not touches(box,route):
                    continue
                faces = crossing_sides(box,route)
                if not faces or (r in intents and decisions[r][0] == 'defer'):
                    if r in active or r in (left,right):
                        conflict_reason = 'unresolved_competing_route'
                    else:
                        decisions[r] = ('defer','approach_without_clearance')
                    continue
                task = self.resolve(r) if r in active else None
                participants[r] = dict(route=route, target=task.target if task else route[-1],
                                       committed=bool(task), entry_side=faces[0], exit_side=faces[1],
                                       source='actual_nav2_plan' if task else 'F1_local_predecessors',
                                       plan_g=task.route_g if task else None,
                                       request_g=task.request_g if task else None,
                                       accepted_g=task.accepted_g if task else None,
                                       token=task.token if task else None, uuid=task.uuid if task else None,
                                       pose_g=self.state(r).stamp, map_g=self.allocator.map['stamp'])
            if len(set(active).intersection(participants)) > 1:
                conflict_reason = 'multiple_active_commitments'
            if not peer:
                conflict_reason = 'common_pose_unavailable'
            elif any(gap(box,peer['poses'][r]) <= STOP_TRAVEL or
                     gap(box,self.state(r).pose) <= STOP_TRAVEL for r in ROBOTS):
                conflict_reason = 'interference_area_not_clear'
            if conflict_reason:
                for r in (left,right):
                    if r in intents:
                        decisions[r] = ('defer',conflict_reason)
                continue
            solution = solve(self.variant,participants)
            order = solution['order']
            parking = {r:self.waiting_position(r,peer,order[:j],routes)
                       for j,r in enumerate(order) if j}
            reason = None
            if not order:
                reason = solution['reason']
            elif any(not w['known'] for w in parking.values()):
                reason = 'waiting_position_not_confirmed_free'
            elif any(not w['stationary'] for w in parking.values()):
                reason = 'waiting_vehicle_not_stationary'
            elif any(w['minimum_separation_m'] < PARK_CLEARANCE for w in parking.values()):
                reason = 'waiting_position_blocks_approach'
            rid = f"{self.session}:{obs['decision_id']}:{left}-{right}"
            self.log('solve', resource=rid, decision_id=obs['decision_id'], map_version=obs['map_version'],
                     bounds=box, participants=participants, solution=solution, parking=parking,
                     changed_robots=order[1:] if not reason else [], rejection=reason)
            if reason:
                for r in participants:
                    if r in intents:
                        decisions[r] = ('defer',reason)
                continue
            selected = Passage(rid, box, participants, order)
            for i,r in enumerate(order):
                if r in intents:
                    decisions[r] = ('granted',None) if i == 0 else ('queued','prior_owner')
        return selected

    def screen_existing(self, intents, peer, decisions):
        p = self.passage
        lease = p.lease
        for robot,route in intents.items():
            if lease and lease.task.robot == robot:
                task, state = lease.task, self.state(robot)
                occupants = sample(p.bounds,robot,peer)['occupied_by'] if peer else ()
                if (lease.entry is not None and may_clear_once(
                        closed=task.closed(state,self.node.goal_handles), idle=state.state=='idle',
                        handle_free=robot not in self.node.goal_handles, stationary=stationary(state),
                        owner=robot, occupants=occupants, attempted=lease.continued,
                        fresh=bool(peer and task.terminal_g is not None and peer['odom_stamps'][robot] > task.terminal_g))
                        and beyond(p.bounds,route[-1],lease.exit_side,ENVELOPE+GOAL_TOLERANCE)
                        and may_grant(owner=robot, occupants=occupants, held_by=robot, continuation=True)):
                    decisions[robot] = ('continue','same_owner_exit')
                else:
                    decisions[robot] = ('defer','awaiting_lease_clearance')
            elif touches(p.bounds,route):
                decisions[robot] = ('defer','resource_held')
            elif any(conflict(route,p.participants[t.robot]['route']) is not None for t in p.waiting):
                decisions[robot] = ('defer','queued_exit_conflict')

    def apply(self, obs, action):
        """Keep the selected policy trace. Delay only after real C0 admission."""
        from tools.exp03.exploration_coordinator import ExplorationCoordinator

        now = self.node.now()
        peer = self.peer(now)
        decisions, intents = {}, {}
        proposed = {r['id']:idx for r,idx in zip(obs['robots'],action.choices) if idx >= 0}
        active, unknown = self.active_paths(now)
        for robot,index in proposed.items():
            target = obs['candidates'][index]['position']
            route, valid = self.routes.get((robot,target),(None,False))
            if not route or not valid:
                decisions[robot] = ('defer','missing_local_plan')
            elif self.blocked_by_withdrawal(robot,target):
                decisions[robot] = ('defer','unchanged_blocker_after_withdrawal')
            elif unknown:
                decisions[robot] = ('defer','unknown_inflight_route')
            else:
                decisions[robot] = ('dispatch',None)
                intents[robot] = route
        if self.passage:
            self.screen_existing(intents,peer,decisions)
            new = None
        else:
            new = self.schedule(obs,intents,active,peer,decisions)
        passage = self.passage or new
        for robot,index in proposed.items():
            disposition,reason = decisions[robot]
            holder = None
            if passage and disposition != 'dispatch':
                holder = passage.lease.task.robot if passage.lease else passage.order[0]
            self.log('intent', decision_id=action.decision_id, map_version=action.map_version,
                     robot=robot, intent_index=index, target=obs['candidates'][index]['position'],
                     disposition=disposition, reason=reason,
                     route=self.routes.get((robot,obs['candidates'][index]['position']),(None,))[0],
                     map_g=self.allocator.map['stamp'], holder=holder,
                     resource=passage.resource if holder else None, unknown_inflight=unknown)
        dispositions = {r:entry[0] for r,entry in decisions.items()}
        restricted, dispatch = ExplorationCoordinator._dispatch_view(obs,action,dispositions)
        self.dispatch_choices = dispatch.choices
        self.deferred = {r:reason for r,(d,reason) in decisions.items() if d == 'defer'}
        proposals,rejected = self.original_apply(restricted,dispatch)
        if rejected:
            return proposals,rejected  # the original HQ classifies a rejected joint action
        if new:
            self.passage = new
            for i,robot in enumerate(new.order):
                task = self.resolve(robot)
                if i == 0:
                    self.grant(task, peer, committed=robot in active)
                    continue
                if proposals.pop(robot) != (task.target,task.token):
                    raise ValueError('Queued task did not receive its original reservation')
                new.waiting.append(task)
                self.log('wait', **task.fields(), resource=new.resource, holder=new.order[i-1],
                         bounds=new.bounds, reason='prior_owner', start_g=now,
                         xy=peer['poses'][robot], deadline_g=min(140., now+MAX_WAIT))
            self.heartbeat()
        elif self.passage:
            for r in proposals:
                if dispositions[r] == 'continue':
                    lease = self.passage.lease
                    previous = lease.task.uuid
                    lease.task = self.resolve(r)
                    lease.task.submit_decision_id = self.allocator.decision_id
                    lease.bound,lease.continued = False,True
                    lease.clear.clear()
                    self.lease_event('continue',predecessor_uuid=previous)
                    self.heartbeat()
        return proposals,rejected

    def grant(self, task, peer, *, committed):
        passage = self.passage
        robot = task.robot
        row = sample(passage.bounds, robot, peer)
        current = passage.lease
        if (not may_grant(owner=robot, occupants=row['occupied_by'],
                          held_by=current.task.robot if current else None)
                or row['occupied_by']):
            raise RuntimeError('Cannot grant an occupied route')
        if not committed:
            task.submit_decision_id = self.allocator.decision_id
        participant = passage.participants[robot]
        passage.lease = Lease(f'{passage.resource}:{robot}:{task.token}', task, self.node.now(),
                              participant['entry_side'], participant['exit_side'])
        self.lease_event('grant', predecessor_lease_id=passage.prior, holder=robot,
                         committed=committed, occupied_at_grant=False, sample=row)
        self.bind()

    def blocked_by_withdrawal(self, robot, target):
        prior = self.withdrawals.get(robot)
        if not prior:
            return False
        target0, owner, token = prior
        blocker = self.state(owner)
        if blocker.token != token or blocker.state == 'idle':
            self.withdrawals.pop(robot)
            return False
        return math.dist(target0,target) < .2

    def dependencies(self):
        # Only an actual queued task depends on a specific holder. The
        # component has one holder and no nested acquisition, hence no
        # cycle between leases. Keep physical blockages separate.
        passage = self.passage
        active = {}
        if passage and passage.lease:
            owner = passage.lease.task
            for task in passage.waiting:
                active[task.robot] = (owner.robot,owner.token,passage.resource,
                    'owner_terminal' if owner.terminal else
                    'owner_entered' if passage.lease.entry else 'owner_approaching')
        if active != self.wait_edges:
            self.log('dependencies',edges=active, previous=self.wait_edges)
            self.wait_edges = active

    def wait_end(self, task, outcome, reason):
        p = self.passage
        p.waiting.remove(task)
        self.log('wait_end', **task.fields(), resource=p.resource, outcome=outcome, reason=reason)

    def withdraw(self, task, reason):
        """Discharge an unsent allocator token without fabricating an action."""
        state = self.state(task.robot)
        if (task.uuid is not None or (task.robot,task.token) in self.node.request_uuids
                or task.robot in self.node.goal_handles or state.state != 'pending'
                or state.token != task.token or state.target != task.target):
            raise RuntimeError('Pending queue lost exclusive ownership')
        if self.passage.lease:
            owner = self.passage.lease.task
            self.withdrawals[task.robot] = (task.target,owner.robot,owner.token)
        self.wait_end(task,'withdrawn',reason)
        self.log('withdrawn', **task.fields(), resource=self.passage.resource, reason=reason)
        self.allocator.tick(self.node.now())
        if not self.allocator.finish(task.robot,task.token,'queued_unsubmitted'):
            raise RuntimeError('Native allocator did not close queued token')

    def drop_queue(self, reason):
        for task in tuple(self.passage.waiting):
            self.withdraw(task,reason)

    def advance_queue(self, peer):
        """Recheck the exact intended endpoint before issuing one delayed request."""
        passage = self.passage
        if not passage.waiting:
            self.passage = None
            return
        task = passage.waiting[0]
        robot, state = task.robot, self.state(task.robot)
        active, unknown = self.active_paths(self.node.now())
        reason = None
        if (not stationary(state) or not self.node.robot_nav_clients[robot].server_is_ready()
                or unknown or any(gap(passage.bounds,peer['poses'][r]) <= STOP_TRAVEL for r in ROBOTS)
                or any(touches(passage.bounds,route) for route in active.values())):
            reason = 'fresh_free_passage_required'
        else:
            path,reason = queued_path(self.allocator,robot,state,task.target,active)
            if path:
                sides = crossing_sides(passage.bounds,path)
                planned = passage.participants[robot]
                if not sides or not beyond(passage.bounds,task.target,sides[1],ENVELOPE+GOAL_TOLERANCE):
                    reason = 'replacement_does_not_cross_and_exit'
                elif any((check := conflict(path,route)) and check['reason'] != 'stopping_envelopes_only'
                         for route in active.values()):
                    reason = 'another_active_conflict'
                else:
                    self.log('revalidate', **task.fields(), resource=passage.resource, route=path,
                             current_map_version=self.allocator.map_version,
                             entry_side=sides[0], exit_side=sides[1], source_g=self.allocator.map['stamp'])
                    planned.update(entry_side=sides[0],exit_side=sides[1],route=path)
        if (not self.live_window(self.node.now()) or state.cancel_requested or
                state.token != task.token or state.state != 'pending' or state.target != task.target
                or task.uuid is not None):
            reason = 'queue_authority_changed'
        if reason:
            self.drop_queue(reason)
            self.passage = None
            return
        self.wait_end(task,'granted','predecessor_released')
        self.grant(task,peer,committed=False)
        self.heartbeat()
        self.node.send_goal(robot,task.target,task.token)

    def monitor(self):
        with self.node.lock:
            p = self.passage
            if not p or self.closed:
                return
            now = self.node.now()
            if not self.live_window(now):
                self.drop_queue('dispatch_window_closed')
                return
            for queued in tuple(p.waiting):
                timeout = self.allocator.task_timeout_s
                age = now - queued.created_g
                if (self.state(queued.robot).cancel_requested or age >= MAX_WAIT
                        or (timeout is not None and age >= timeout)):
                    self.drop_queue('pending_timeout_or_revoked')
                    break
            lease = p.lease
            peer = self.peer(now)
            if peer is None:
                if (self.node.peer_keepout_state is None or
                        self.node.peer_keepout_state['sequence'] != lease.last_peer):
                    lease.clear.clear()
                return
            if peer['sequence'] <= lease.last_peer:
                return
            lease.last_peer = peer['sequence']
            task = lease.task
            robot = task.robot
            receipt = sample(p.bounds,robot,peer)
            if set(receipt['occupied_by']) - {robot}:
                self.lease_event('violation',reason='nonowner_occupancy',sample=receipt)
                self.node.halt('exp08_nonowner_occupancy')
                return
            if (lease.entry is None and lease.bound and receipt['footprint_gap_m'] <= 0
                    and receipt['odom_g'] >= max(task.accepted_g,lease.issued_g)):
                lease.entry = receipt
                self.lease_event('entry',sample=receipt)
            state = self.state(robot)
            closed = task.closed(state,self.node.goal_handles)
            no_motion = (task.accepted_g is None and task.terminal_g is not None
                         and (task.uuid is None or (task.response is None and task.response_ack)))
            if not closed and not no_motion:
                lease.clear.clear()
                return
            # Unentered tasks may be revoked after closure and three clear
            # samples. Such revocations never earn a handoff.
            entered = lease.entry is not None
            outgoing = beyond(p.bounds,receipt['xy'],lease.exit_side)
            clear = advance_clear(lease.clear, receipt,
                                  entered_g=lease.entry['odom_g'] if entered else lease.issued_g,
                                  terminal_g=task.terminal_g,
                                  direction_ok=(closed and outgoing) if entered else True)
            if lease.clear and lease.clear[-1] is receipt:
                self.lease_event('clear',sample=receipt,clear_count=len(lease.clear))
            if not clear:
                return
            if not entered:
                self.lease_event('revoke', reason='no_confirmed_entry',clear_samples=lease.clear)
                self.drop_queue('predecessor_did_not_cross')
                self.passage = None
            else:
                self.lease_event('release', entry=lease.entry, clear_samples=lease.clear,
                                 terminal_g=task.terminal_g, raw_status=task.raw_status,
                                 direction_ok=outgoing, terminal=task.terminal)
                p.prior, p.lease = lease.lease_id, None
                self.advance_queue(peer)
            self.heartbeat()

    def heartbeat(self):
        """A complete actuator permission carries both the live UUID and lease."""
        with self.node.lock:
            self.dependencies()
            now = self.node.now()
            enabled = self.live_window(now)
            p = self.passage
            lease = p.lease if p else None
            wire = None
            owner_ok = False
            waiting_xy = []
            if lease:
                task = lease.task
                wire = dict(lease_id=lease.lease_id,robot=task.robot,token=task.token,
                            bounds=p.bounds,exit_side=lease.exit_side)
                peer = self.peer(now)
                owner_ok = (peer and lease.bound and all(gap(p.bounds,peer['poses'][r]) > STOP_TRAVEL
                            for r in ROBOTS if r != task.robot))
                if owner_ok:
                    waiting_xy = [peer['poses'][t.robot] for t in p.waiting]
            self.seq += 1
            for robot in ROBOTS:
                state = self.state(robot)
                task = self.resolve(robot)
                action = None
                if (enabled and task and task.live(state)
                        and self.node.request_uuids.get((robot,task.token)) == task.uuid
                        and (not lease or lease.task.robot != robot or (lease.task is task and owner_ok))):
                    action = dict(uuid=task.uuid,token=task.token,target=task.target,request_g=task.request_g)
                self.publish(dict(version=VERSION,session_id=self.session,robot=robot,
                                  issued_g=now,expires_g=now+.25,seq=self.seq,lease=wire,
                                  waiting_xy=waiting_xy,action=action))

    def close(self, reason):
        self.closed = True
        self.timer.cancel()
        self.permit_timer.cancel()
        retained = []
        if self.passage:
            self.drop_queue('stop_before_dispatch')
            if self.passage.lease:
                retained.append(self.passage.lease.lease_id)
                self.lease_event('retained', reason='stop_without_release',
                                 entry=self.passage.lease.entry, terminal=self.passage.lease.task.terminal)
        self.heartbeat()
        self.log('closed', reason=reason, retained_leases=retained)


def install(node, startup, session, variant):
    from peer_keepout import state_fresh
    from rclpy.clock import Clock, ClockType
    from std_msgs.msg import String

    pub = node.create_publisher(String,PERMIT_TOPIC,len(ROBOTS))

    def publish(row):
        pub.publish(String(data=json.dumps(row,allow_nan=False,separators=(',',':'))))

    coordinator = Coordinator(node,startup,session,variant,publish,state_fresh)
    capture_routes(node.allocator,coordinator.routes,coordinator.grids)
    node.record = coordinator.observe_after(node.record)
    node.allocator.emit = coordinator.observe_after(node.allocator.emit)
    node.allocator.apply = coordinator.apply
    node._exp08_coordinator = coordinator
    coordinator.timer = node.create_timer(MONITOR_PERIOD_S,coordinator.monitor)
    coordinator.permit_timer = node.create_timer(.10,coordinator.heartbeat,
                                                 clock=Clock(clock_type=ClockType.STEADY_TIME))
    coordinator.log('installed', pid=os.getpid(), revision=VERSION, budget=BUDGET,
                    max_sample_age_s=MAX_SAMPLE_AGE, body_radius_m=BODY, stop_travel_m=STOP_TRAVEL,
                    max_plan_age_s=MAX_PLAN_AGE, max_queue_wait_s=MAX_WAIT,
                    clear_samples=CLEAR_SAMPLES, parking_clearance_m=PARK_CLEARANCE,
                    permit_topic=PERMIT_TOPIC)
    return coordinator
