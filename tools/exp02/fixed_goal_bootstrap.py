"""EXP-02 HQ entry for A0 diagnostics or sealed v3 D0 exploration.

The runner executes ``/mnt/tools/exp02/fixed_goal_bootstrap.py`` in place of
the HQ entry only and passes the original HQ argv, ``BASE26_SELECTION=plain``,
the real ``BASE26_MAP`` and ``EXP02_WORKORDER=/mnt/...``. The JSON workorder is
``{"scenario_id":"S01", "goals":[{"robot":"tb1", "x":1.5, "y":0,
"release_g":25, "goal_id":"cross-east"}]}``. Coordinates are in ``merge_map``.
``goal_id`` is optional and defaults to the one-based input row number as a
string. Extra fields are workorder metadata. The optional ``mode`` defaults
to ``fixed``. Use ``mode="exploration"`` with no goals for F0/A0/C0 (e.g. S04).

Fixed goals become eligible on the first frozen G-clock decision slot at or
after release (G25, G30, …, G135 in stage v2). They queue per robot, by release
then input order, while it owns work. A goal gets one allocator attempt when
state is ready and the robot is idle. Rejections are outcomes. Use a second
explicit row for a retry. A fixed goal can be rejected if prewarm SLAM has not
observed its endpoint. Shared navigation still needs all three original first
successes, so a case with fewer successes can stay on own SLAM throughout.

The fixed arm supplies named endpoints in place of F0 candidate generation
(including inflation, frontier history and route/path-budget screening) and
L6 utility, enumeration and maximum-participation masking. C0 seed-route,
initial/same-slot prefix and active-route checks of exploration candidates
are outside this fixed-task arm. Peer endpoint validity, idle-body clearance,
target separation, robot ownership and the own/shared Smac goal cell checks
still apply. Nav2, its peer costmaps, native progress/cancellation, goal budget,
and the independent A0 UUID/safety/stop chain retain their original ownership.
Only the real NavigateToPose pipeline submits a goal. Contact and Gazebo
truth stay in the independent evaluator. Passive plan evidence is associated
by time, frame and endpoint because a Nav2 Path message has no action UUID.
``exp02_fixed_endpoint_rejection`` records the received grids and peer gate
under the allocator lock. Nearby free cells are offline fixture evidence,
with no reachability claim and no replacement-goal behavior.
"""

from dataclasses import dataclass
from heapq import nsmallest
import json
import math
import os
from pathlib import Path
import sys


REPO = Path(__file__).resolve().parents[2]
NS = 1_000_000_000
ROBOTS = ('tb1', 'tb2', 'tb3')
NEARBY_RADIUS_M = 1.0
NEARBY_LIMIT = 5


@dataclass(frozen=True)
class FixedGoal:
    goal_id: str
    robot: str
    target: tuple
    release_ns: int

    def fields(self):
        return dict(goal_id=self.goal_id, robot=self.robot, target=self.target,
                    release_g=self.release_ns / NS)


def load_workorder(path):
    spec = json.loads(path.read_text())
    scenario = spec['scenario_id']
    mode = spec.get('mode', 'fixed')
    rows = spec.get('goals', [])
    if not isinstance(scenario, str) or not scenario.strip():
        raise ValueError('EXP-02 needs a nonempty scenario_id')
    if mode not in ('fixed', 'exploration') or not isinstance(rows, list):
        raise ValueError('EXP-02 requires mode fixed or exploration and a goal list')
    if bool(rows) != (mode == 'fixed'):
        raise ValueError('EXP-02 fixed mode needs goals and exploration mode needs an empty list')

    goals = []
    ids = set()
    for index, row in enumerate(rows, 1):
        goal_id = row.get('goal_id', str(index))
        robot = row['robot']
        x, y, release = (row[key] for key in ('x', 'y', 'release_g'))
        if (not isinstance(goal_id, str) or not goal_id.strip() or goal_id in ids
                or robot not in ROBOTS or row.get('frame', 'merge_map') != 'merge_map'
                or not all(type(value) in (int, float) and math.isfinite(value)
                           for value in (x, y, release)) or release < 0):
            raise ValueError(f'Invalid or duplicate EXP-02 goal at row {index}')
        ids.add(goal_id)
        goals.append(FixedGoal(goal_id, robot, (float(x), float(y)), round(release * NS)))
    return scenario, mode, tuple(sorted(goals, key=lambda goal: goal.release_ns))


def stamp_fields(stamp):
    return dict(sec=stamp.sec, nanosec=stamp.nanosec)


def quaternion_fields(q):
    return [q.x, q.y, q.z, q.w]


def grid_endpoint_evidence(grid, local_point, now, to_common, *, own):
    from nav2_goal_guard import costmap_floor_cell

    if grid is None:
        return None

    info = grid.info
    stamp = grid.header.stamp
    origin = info.origin
    q = origin.orientation
    q_valid = math.isclose(sum(component**2 for component in quaternion_fields(q)), 1., abs_tol=1e-5)
    # Same yaw and inverse origin rotation as HeadquartersControl. Smac's
    # Costmap2D floor check instead uses the unrotated grid origin.
    yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
    res, width, height = info.resolution, info.width, info.height
    evidence = dict(frame=grid.header.frame_id, stamp=stamp_fields(stamp),
                    map_load_stamp=stamp_fields(info.map_load_time),
                    source_age_sim_s=now - (stamp.sec + stamp.nanosec / NS),
                    origin_xy=[origin.position.x, origin.position.y],
                    origin_quaternion_xyzw=quaternion_fields(q), origin_yaw_rad=yaw,
                    origin_quaternion_unit=q_valid, resolution_m=res, width=width, height=height)
    if local_point is None:
        return evidence

    x, y = local_point.x, local_point.y
    dx, dy = x-origin.position.x, y-origin.position.y

    def cell(col, row):
        in_bounds = 0 <= col < width and 0 <= row < height
        return dict(col=col, row=row, in_bounds=in_bounds,
                    value=int(grid.data[row*width+col]) if in_bounds else None)

    floor = cell(math.floor(dx/res), math.floor(dy/res))
    floor['value'] = costmap_floor_cell(grid, x, y)
    evidence['costmap_floor_cell'] = floor

    cosine, sine = (math.cos(yaw), math.sin(yaw)) if own else (1., 0.)
    gx, gy = (cosine*dx + sine*dy)/res, (-sine*dx + cosine*dy)/res
    if own:
        evidence['own_aligned_cell'] = cell(math.floor(gx), math.floor(gy)) if q_valid else None
        if not q_valid:
            return evidence

    def free_cells():
        reach = NEARBY_RADIUS_M / res
        for row in range(max(0, math.floor(gy-reach)), min(height, math.floor(gy+reach)+1)):
            for col in range(max(0, math.floor(gx-reach)), min(width, math.floor(gx+reach)+1)):
                if grid.data[row*width+col] != 0:
                    continue
                distance = math.hypot(col+.5-gx, row+.5-gy)*res
                if distance <= NEARBY_RADIUS_M:
                    yield distance, row, col

    nearby = []
    for distance, row, col in nsmallest(NEARBY_LIMIT, free_cells()):
        px, py = (col+.5)*res, (row+.5)*res
        xy = (origin.position.x + cosine*px - sine*py, origin.position.y + sine*px + cosine*py)
        nearby.append(dict(row=row, col=col, local_xy=xy, merge_map_xy=to_common(*xy), distance_m=distance,
                           costmap_floor_value=costmap_floor_cell(grid, *xy)))
    evidence.update(nearby_search_radius_m=NEARBY_RADIUS_M, nearby_free_cells=nearby)
    return evidence


def rejected_endpoint_evidence(node, goal):
    """Read the allocator's received inputs without re-running the stateful Smac gate."""
    from peer_keepout import state_fresh, target_allowed
    from shared_navigation_map import MAX_SOURCE_AGE_SIM_S
    from tf2_ros import TransformException

    robot, target = goal.robot, goal.target
    now = node.now()
    peer = node.peer_keepout_state
    peer_evidence = dict(fresh=state_fresh(peer, now), allowed=target_allowed(robot, target, peer, now),
                         evaluated_at_g=now)
    if peer is not None:
        peer_evidence.update({key: peer[key] for key in
                              ('ready', 'sequence', 'generated_sim', 'odom_stamps', 'correction_stamps')})

    point, rotation, alignment_error = None, None, None
    try:
        point, rotation = node.local_point(robot, target)
    except TransformException as error:
        alignment_error = f'{type(error).__name__}: {error}'

    def to_common(x, y):
        # Inverse of the same rigid alignment with the offset taken from the
        # transformed target. Both local points are on the target's local plane.
        q = rotation
        dx, dy = x-point.x, y-point.y
        return (target[0] + (1-2*(q.y*q.y+q.z*q.z))*dx + 2*(q.x*q.y+q.w*q.z)*dy,
                target[1] + 2*(q.x*q.y-q.w*q.z)*dx + (1-2*(q.x*q.x+q.z*q.z))*dy)

    own = grid_endpoint_evidence(node.local_maps.get(robot), point, now, to_common, own=True)
    shared = grid_endpoint_evidence(node.shared_navigation_maps.get(robot), point, now, to_common, own=False)
    if own is not None:
        own['topic'] = f'/{robot}/map'
    if shared is not None:
        shared['topic'] = node.shared_navigation_map_topics[robot]
        shared['fresh_for_goal_guard'] = 0 <= shared['source_age_sim_s'] <= MAX_SOURCE_AGE_SIM_S
    return dict(local_frame='map', local_xyz=[point.x, point.y, point.z] if point is not None else None,
                merge_map_to_local_quaternion_xyzw=quaternion_fields(rotation) if rotation is not None else None,
                alignment_error=alignment_error, own_grid=own, shared_grid=shared, peer_endpoint=peer_evidence)


class FixedDispatch:
    def __init__(self, node, startup, goals, record):
        self.node = node
        self.startup = startup
        self.pending = list(goals)
        self.record = record
        self.by_token = {}
        contract = startup.contract
        self.period_ns = contract['decision_period_ns']
        first = contract['first_decision_ns']
        end = contract['decision_permission_end_ns']
        self.last_slot = first + ((end - 1 - first) // self.period_ns) * self.period_ns
        if any(goal.release_ns > self.last_slot for goal in goals):
            raise ValueError(f'EXP-02 release_g exceeds the last HQ slot G{self.last_slot / NS:g}')

    def apply(self, goals):
        """Send a narrow fixed-endpoint snapshot to the unchanged allocator."""
        from multi_robot_exploration.allocation import KEEP, WAIT, JointAction, frozen

        allocator = self.node.allocator
        robots = tuple(allocator.robots.values())
        allocator.decision_id += 1
        # A rejected fixed endpoint is not evidence against a generated frontier.
        candidates = tuple(dict(robot=goal.robot, position=goal.target, traditional_eligible=False)
                           for goal in goals)
        indexes = {goal.robot: index for index, goal in enumerate(goals)}
        observation = frozen(dict(
            decision_id=allocator.decision_id, map_version=allocator.map_version, trigger=None,
            robots=tuple(dict(id=robot.name, state=robot.state, task_token=robot.token)
                         for robot in robots),
            candidates=candidates,
            action_mask=tuple(tuple(candidate['robot'] == robot.name for candidate in candidates)
                              for robot in robots),
            goal_separation_m=allocator.goal_separation_m,
            idle_body_goal_clearance_m=allocator.idle_body_goal_clearance_m,
            idle_body_positions={robot.name: robot.pose for robot in robots if robot.state == 'idle'},
        ))
        action = JointAction(allocator.decision_id, allocator.map_version, tuple(
            KEEP if robot.state != 'idle' else indexes.get(robot.name, WAIT) for robot in robots))
        proposals, rejected = allocator.apply(observation, action)
        return proposals, rejected, action

    def allocate_common(self):
        """Keep frozen attempt, freshness, lifetime and dispatch boundaries."""
        node = self.node
        allocator = node.allocator
        result = dict(state='exp02_no_due_goal', proposals={}, rejected={})
        # FixedStartupGate advances next_slot before calling the original
        # decision_callback. Use the admitted planned slot, even if callback
        # entry or dispatch was slightly later on the actual ROS/G clock.
        slot = self.startup.next_slot - self.period_ns
        with node.ledger.call('ros_joint_decision_attempt'):
            with node.lock:
                allocator.tick(node.now())
                if allocator.halted:
                    return dict(result, state='halted')
                if node.decisions >= node.config['episode_decisions']:
                    node.halt('decision_budget')
                    return dict(result, state='decision_budget')

                due = [goal for goal in self.pending if goal.release_ns <= slot]
                ages = {robot.name: None if robot.pose is None else allocator.now - robot.stamp
                        for robot in allocator.robots.values()}
                if allocator.map is None or None in ages.values():
                    blocked = 'awaiting_observation'
                elif any(age > 2. for age in ages.values()):
                    blocked = 'awaiting_fresh_state'
                else:
                    blocked = None

                batch = {}
                for goal in due:
                    reason = blocked
                    if reason is None and allocator.robots[goal.robot].state != 'idle':
                        reason = 'active_task_protected'
                    if reason is None and goal.robot in batch:
                        reason = 'earlier_goal_in_same_slot'
                    if reason is None:
                        batch[goal.robot] = goal
                    else:
                        self.record('exp02_fixed_goal_deferred', **goal.fields(), planned_g=slot / NS,
                                    reason=reason, final_slot=slot == self.last_slot,
                                    pose_ages_s=ages if blocked else None)

                if batch:
                    proposals, rejected, action = self.apply(tuple(batch.values()))
                    node.decisions += 1
                    for robot, goal in batch.items():
                        self.pending.remove(goal)
                        token = proposals[robot][1] if robot in proposals else None
                        if token is not None:
                            self.by_token[(robot, token)] = goal.goal_id
                        self.record('exp02_fixed_goal_attempt', **goal.fields(), planned_g=slot / NS,
                                    decision_id=action.decision_id, map_version=action.map_version,
                                    shared_navigation_active=node.shared_navigation_map_active,
                                    token=token, allocator_rejection=rejected.get(robot))
                        if robot in rejected:
                            self.record('exp02_fixed_endpoint_rejection', **goal.fields(), planned_g=slot / NS,
                                        decision_id=action.decision_id, map_version=action.map_version,
                                        shared_navigation_active=node.shared_navigation_map_active,
                                        allocator_rejection=rejected[robot], **rejected_endpoint_evidence(node, goal))
                    result = dict(state='applied', proposals=proposals, rejected=rejected, action=action)
                elif due:
                    result['state'] = blocked or 'exp02_waiting_for_owner'
                node.dispatch_requested_cancels()
            for robot, (target, token) in result['proposals'].items():
                node.send_goal(robot, target, token)
        return result


def install_plan_evidence(node, record, endpoint_tolerance, dispatch):
    from nav_msgs.msg import Path as NavPath

    def receive(message, robot):
        with node.lock:
            stamp = message.header.stamp
            plan_g = stamp.sec + stamp.nanosec / NS
            points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
            frame = message.header.frame_id
            state = node.allocator.robots[robot]
            request = node._nav2_goal_guard.requests.get(robot)
            owned_request = (request if request and request['token'] == state.token
                             and (state.state == 'pending' or (state.state == 'active'
                                  and state.uuid == request['uuid'])) else None)
            endpoint_error = math.dist(points[-1], owned_request['xy']) if points and owned_request else None
            matched = bool(owned_request and frame == owned_request['frame']
                           and plan_g >= owned_request['request_sim']
                           and endpoint_error is not None and endpoint_error <= endpoint_tolerance)
            record('exp02_nav2_plan', robot=robot, source=f'/{robot}/plan', plan_g=plan_g,
                   frame=frame, points=points, owner_state=state.state,
                   owner_token=state.token if state.state != 'idle' else None, owner_uuid=state.uuid,
                   goal_id=dispatch.by_token.get((robot, state.token)) if dispatch and matched else None,
                   associated_request_uuid=owned_request['uuid'] if matched else None,
                   endpoint_error_m=endpoint_error, association='frame_stamp_endpoint' if matched else None)

    for robot in node.allocator.robots:
        node.subscriptions_kept.append(node.create_subscription(
            NavPath, f'/{robot}/plan', lambda message, robot=robot: receive(message, robot), 1))


def main():
    workorder = Path(os.environ['EXP02_WORKORDER'])
    scenario, mode, goals = load_workorder(workorder)
    sys.path[:0] = [str(REPO / path) for path in ('net01', 'net01/room_coordination', 'workspace/gz01',
                                                'workspace/src/multi_robot_exploration')]
    import exploration_controller_bootstrap
    import fixed_startup
    import shared_navigation_map
    from multi_robot_exploration.allocation import Allocator
    from navigation_stage.four_transport_contract import validate_environment
    from plain_selector import install_plain_selector
    from route_admission import attach, install_allocator

    env = os.environ
    validate_environment(env, headquarters=True)
    if env.get('BASE26_SELECTION') != 'plain' or not env.get('BASE26_MAP'):
        raise ValueError('EXP-02 needs the plain stack and the actual map ID')
    gateway = env['NET01_DIRECT_REFERENCE'] == '0'
    if gateway:
        from tools.tb_t98.transport import TRANSPORT, check_hq_inputs
        config = json.loads(Path(env['EXP02_READY']).read_text())
        if (mode != 'exploration' or config['tb_t98']['transport'] != TRANSPORT
                or env['NET01_MODE'] != 'A' or env['NET01_ROS_DELAY_WALL_MS'] != '0'):
            raise ValueError('Only v3 D0 exploration can use the gateway HQ')
    planner = json.loads((REPO / 'net01/config/NAVIGATION_SMAC2D_FLOOR_V4.json').read_text())
    if env.get('NET01_NAVIGATION_PLANNER_REVISION') != planner['revision']:
        raise ValueError('EXP-02 needs the frozen stage-v2 Smac planner and goal guard')

    original_shared = shared_navigation_map.install_hq
    original_startup = fixed_startup.install_startup_gate
    original_observation = Allocator.get_observation

    def install_coordinated_hq(node, revision):
        original_shared(node, revision)
        attach(node)
        install_plain_selector(node)

    def install_diagnostic_hq(node, profile):
        startup = original_startup(node, profile)

        def record(kind, **fields):
            node.record(dict(kind=kind, sim=node.now(), scenario_id=scenario, **fields))

        dispatch = None
        if mode == 'fixed':
            dispatch = FixedDispatch(node, startup, goals, record)
            node.allocate_common = dispatch.allocate_common
        install_plan_evidence(node, record, planner['tolerance'], dispatch)
        if gateway:
            check_hq_inputs(node)
        record('exp02_hq_workorder', workorder=str(workorder), mode=mode, map=env['BASE26_MAP'],
               frame='merge_map', goals=[goal.fields() for goal in goals],
               frontier_policy_and_c0_route_checks=mode == 'exploration',
               safety_owner=('D0 R92 local guards and stop authority' if gateway else
                             'original A0 external safety and stop authority'))
        return startup

    # Same frozen install sequence as navigation_stage/plain_bootstrap.py.
    # Scene/workorder admission belongs to the diagnostic runner.
    install_allocator(Allocator)
    shared_navigation_map.install_hq = install_coordinated_hq
    fixed_startup.install_startup_gate = install_diagnostic_hq
    try:
        return exploration_controller_bootstrap.main()
    finally:
        fixed_startup.install_startup_gate = original_startup
        shared_navigation_map.install_hq = original_shared
        Allocator.get_observation = original_observation


if __name__ == '__main__':
    main()
