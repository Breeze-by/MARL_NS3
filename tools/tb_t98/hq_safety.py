"""New Waffle orders only. Keep C0 admission independent of map switching."""
from dataclasses import dataclass

from action_msgs.srv import CancelGoal
from active_route_guard import install_active_route_guard
from consumer_trace import traced_headquarters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shared_navigation_map import MAX_SOURCE_AGE_SIM_S, ROBOTS, link_topic, stamp
from .cadence import HQ_REVISION, MOTION


# Match the D0 /tbN/map writer and the fusion reader. A late HQ can receive
# their retained history as a burst. The cache still uses the source header.
MAP_TOPICS = {topic for r in ROBOTS for topic in (f'/{r}/map', link_topic(r))}
MAP_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def map_headquarters(original, startup=None):
    class MapHeadquarters(traced_headquarters(original, startup)):
        hq_revision = HQ_REVISION

        def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
            if topic in MAP_TOPICS:
                qos_profile = MAP_QOS
            return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)

    return MapHeadquarters


# In simulation time, independent of the allocation period. An accepted
# CancelGoal reply is not the NavigateToPose terminal.
CANCEL_LIMIT_NS = 2_000_000_000


@dataclass
class Cancellation:
    token: int
    uuid: str
    started_ns: int
    reply: object = None
    acknowledged: bool = False


class CancelGuard:
    def __init__(self, node):
        self.node = node
        self.pending = {}
        self.response = node.goal_response_callback
        self.result = node.goal_result_callback

    def fault(self, robot, request, reason):
        node = self.node
        node.worker_error = f'{robot} cancel {request.uuid}: {reason}'
        node.allocator.stop('hq_cancel_fault')
        node.record(dict(kind='hq_cancel_fault', robot=robot, sim=node.now(),
                         uuid=request.uuid, token=request.token, reason=reason))
        # The original HQ spin/exit supervisor owns the independent stop.
        raise RuntimeError(node.worker_error)

    def poll(self):
        node = self.node
        now = node.get_clock().now().nanoseconds
        for robot, request in list(self.pending.items()):
            state = node.allocator.robots[robot]
            if state.token != request.token or state.state == 'idle':
                del self.pending[robot]
                continue
            if now - request.started_ns >= CANCEL_LIMIT_NS:
                self.fault(robot, request, 'terminal_timeout' if request.acknowledged else 'cancel_timeout')
            reply = request.reply
            if reply is None or request.acknowledged or not reply.done():
                continue
            if reply.exception() is not None:
                self.fault(robot, request, str(reply.exception()))
            response = reply.result()
            ids = [bytes(goal.goal_id.uuid).hex() for goal in response.goals_canceling]
            # The action may already have finished at the server. Only the
            # existing GetResult callback can release the corresponding UUID.
            if response.return_code != CancelGoal.Response.ERROR_GOAL_TERMINATED and (
                    response.return_code != CancelGoal.Response.ERROR_NONE or ids != [request.uuid]):
                self.fault(robot, request, f'cancel returned {response.return_code}, goals={ids}')
            request.acknowledged = True
            node.record(dict(kind='hq_cancel_response', sim=node.now(), robot=robot,
                             token=request.token, uuid=request.uuid, return_code=response.return_code,
                             goals_canceling=ids))

    def dispatch(self):
        self.poll()
        node = self.node
        for robot, state in node.allocator.robots.items():
            if not state.cancel_requested:
                continue
            if robot not in self.pending:
                self.pending[robot] = Cancellation(state.token, node.request_uuids[robot, state.token],
                                                   node.get_clock().now().nanoseconds)
            request = self.pending[robot]
            if state.state == 'pending' or request.reply is not None:
                continue
            handle = node.goal_handles[robot]
            if state.uuid != request.uuid or bytes(handle.goal_id.uuid).hex() != request.uuid:
                self.fault(robot, request, 'goal ownership mismatch')
            if state.condition == 'task_timeout_cancel_required':
                node.mark_timeout_cancel(robot, state.token)
            try:
                request.reply = handle.cancel_goal_async()
            except RuntimeError as error:
                self.fault(robot, request, f'cancel request failed: {error}')
        self.poll()

    def goal_response(self, robot, token, future):
        node = self.node
        state = node.allocator.robots[robot]
        if (node.allocator.halted or state.token != token or state.state != 'pending'
                or not state.cancel_requested or not future.result().accepted):
            return self.response(robot, token, future)
        # Late real acceptance. Let the original callback retain its handle
        # and subscribe to GetResult, then revoke it in this same HQ callback.
        with node.lock:
            state.cancel_requested = False
            try:
                self.response(robot, token, future)
            finally:
                state.cancel_requested = state.state != 'idle'
            self.dispatch()

    def goal_result(self, robot, token, result):
        request = self.pending.get(robot)
        if request is not None and request.token == token:
            if self.node.get_clock().now().nanoseconds - request.started_ns >= CANCEL_LIMIT_NS:
                self.fault(robot, request, 'terminal_timeout')
            if result.status not in (4, 5, 6):
                self.fault(robot, request, f'invalid terminal status {result.status}')
            del self.pending[robot]
        return self.result(robot, token, result)


class RouteInputs:
    """Enable the existing plan guard for both own and shared navigation.

    Only its phase gate changes. The real HQ's map source, plan subscriptions,
    acceptance stamps, owner UUID checks, TF and clearance stay unchanged.
    """
    shared_navigation_map_active = True

    def __init__(self, node):
        self.node = node

    def __getattr__(self, name):
        return getattr(self.node, name)

    def record(self, event):
        if event['kind'] == 'active_route_guard_snapshot':
            self.plans = event['plans']
        self.node.record(event)


def stale_maps(node):
    now = node.now()
    stamps = {'/merge_map': node.allocator.map['stamp']}
    for robot in node.allocator.robots:
        own = node.local_maps.get(robot)
        stamps[f'/{robot}/map'] = stamp(own) if own is not None else None
        if node.shared_navigation_map_active:
            shared = node.shared_navigation_maps.get(robot)
            stamps[node.shared_navigation_map_topics[robot]] = stamp(shared) if shared is not None else None
    return {topic: value for topic, value in stamps.items()
            if value is None or not 0 <= now - value <= MAX_SOURCE_AGE_SIM_S}


def install_hq(node, planner_tolerance):
    allocator = node.allocator
    per_robot = getattr(node, 'hq_revision', None) == HQ_REVISION
    routes = RouteInputs(node)
    install_active_route_guard(routes, planner_tolerance)
    node._observe_active_route_goal_accepted = routes._observe_active_route_goal_accepted
    prepare_routes = allocator.active_route_guard
    # Preserve the first all-idle prefix rule. C0 simultaneous checks cover
    # every later dispatch, even if a first success has yet to arrive.
    allocator.room_coordination_active = lambda: bool(allocator.history) or any(
        r.state != 'idle' for r in allocator.robots.values())

    cancel = CancelGuard(node)
    node.goal_response_callback = cancel.goal_response
    node.goal_result_callback = cancel.goal_result
    node.dispatch_requested_cancels = cancel.dispatch
    node.create_timer(.05, cancel.poll)

    def prepare():
        cancel.poll()
        admit = prepare_routes()
        missing = [r.name for r in allocator.robots.values()
                   if r.state != 'idle' and r.name not in routes.plans]
        stale = stale_maps(node)
        cancelling = [r.name for r in allocator.robots.values() if r.cancel_requested]
        if missing or stale or cancelling:
            # A stale merged map or unknown peer route affects every new
            # assignment. A stale local cache affects only its own consumer.
            block_all = missing or cancelling or '/merge_map' in stale or not per_robot
            blocked = [r.name for r in allocator.robots.values() if r.state == 'idle' and (
                block_all or f'/{r.name}/map' in stale or
                (node.shared_navigation_map_active and node.shared_navigation_map_topics[r.name] in stale))]
            node.record(dict(kind='hq_dispatch_deferred', sim=node.now(), decision_id=allocator.decision_id,
                             missing_routes=missing, stale_maps=stale, cancelling=cancelling,
                             blocked_robots=blocked))
            # A guard must be present even on the first all-idle slot.
            def admit_fresh(candidate, route):
                return candidate['robot'] not in blocked and (admit is None or admit(candidate, route))
            return admit_fresh
        return admit

    allocator.active_route_guard = prepare
    node.record(dict(kind='hq_safety_applied', sim=node.now(), revision=MOTION,
                     **(dict(hq_revision=HQ_REVISION, map_depth=MAP_QOS.depth) if per_robot else {}),
                     map_age_limit_s=MAX_SOURCE_AGE_SIM_S, cancel_limit_ns=CANCEL_LIMIT_NS))
