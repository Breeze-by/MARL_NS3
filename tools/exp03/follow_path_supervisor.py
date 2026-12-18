"""Opt-in independent ROS-A0 FollowPath observation and shutdown evidence.

Call install(run_network_case) before its main(). Append bag_topics() to the
existing recorder if raw topics are required. The same Gazebo observer spins
these subscriptions and services. It never submits a goal or a motion command.

The authority flushes its original rl_actual_nav2_goal_request before DDS
SendGoal and records actual response and result in allocation-events.jsonl.
FollowPath records carry action=follow_path and action_endpoint=/<robot>/follow_path
in addition to the original robot, token and UUID. A journal result is
corroboration. Closure requires an independent terminal status or GetResult.
"""

from collections import defaultdict
import os
import re
import time


ROBOTS = ('tb1', 'tb2', 'tb3')
ACTION = 'follow_path'
ACTION_ENDPOINTS = tuple(f'/{robot}/{ACTION}' for robot in ROBOTS)
TERMINAL = (4, 5, 6)
REQUEST = 'rl_actual_nav2_goal_request'
RESPONSE = 'rl_actual_nav2_goal_response'
RESULT = 'rl_actual_nav2_goal_result'
CHILD_EVENTS = {
    'exp03_exploration_child_sending': REQUEST,
    'exp03_exploration_child_response': RESPONSE,
    'exp03_exploration_child_result': RESULT,
}


def endpoint(robot, suffix):
    return f'/{robot}/{ACTION}/_action/{suffix}'


def bag_topics(robots=ROBOTS):
    return [endpoint(robot, suffix) for robot in robots for suffix in ('status', 'feedback')]


def _journal_kind(row):
    kind = row.get('kind')
    if row.get('schema') == 'exp03-exploration-child-v1':
        return CHILD_EVENTS.get(kind)
    if kind in (REQUEST, RESPONSE, RESULT) and (
            row.get('action') == ACTION or row.get('action_endpoint') in ACTION_ENDPOINTS):
        return kind
    return None


def _is_follow_path(row):
    return _journal_kind(row) is not None


def _dispatch_records(rows, robots):
    requests, replies, results, errors = {}, {}, {}, []
    for row in rows:
        kind = _journal_kind(row)
        if kind is None:
            continue
        robot, uuid, token = (row.get(key) for key in ('robot', 'request_uuid', 'token'))
        if (robot not in robots or row.get('action') != ACTION
                or row.get('action_endpoint') != f'/{robot}/{ACTION}'
                or not isinstance(uuid, str) or not re.fullmatch('[0-9a-f]{32}', uuid)
                or uuid == '0' * 32 or type(token) is not int):
            errors.append(f'Invalid FollowPath journal identity: {robot}/{uuid}/{token}')
            continue
        key = robot, uuid
        if kind == REQUEST:
            if key in requests:
                errors.append(f'Duplicate FollowPath request: {robot}/{uuid}')
            requests[key] = token
        elif requests.get(key) != token:
            errors.append(f'Unmatched FollowPath journal evidence: {robot}/{uuid}/{token}')
        elif kind == RESPONSE:
            accepted = row.get('accepted')
            if (key in replies or type(accepted) is not bool
                    or (accepted and row.get('accepted_uuid') != uuid)):
                errors.append(f'Invalid FollowPath response: {robot}/{uuid}')
            else:
                replies[key] = accepted
        else:
            status = row.get('raw_status')
            if type(status) is not int or status not in TERMINAL or results.get(key, status) != status:
                errors.append(f'Invalid FollowPath result: {robot}/{uuid}')
            else:
                results[key] = status
    return requests, replies, results, errors


class FollowPathSupervisor:
    def __init__(self, observer, robots):
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from nav2_msgs.action import FollowPath
        from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data

        self.observer = observer
        self.robots = robots
        self.spin_once = rclpy.spin_once
        self.cancel_type = CancelGoal
        self.result_type = FollowPath.Impl.GetResultService
        self.observed = set()
        self.feedback_seen = set()
        self.status_states = defaultdict(set)
        self.terminals = defaultdict(set)
        self.cancel_clients, self.result_clients = {}, {}
        self.begin_stop()
        for robot in robots:
            resolved = {suffix: observer.resolve_topic_name(endpoint(robot, suffix))
                        for suffix in ('status', 'feedback')}
            resolved.update({suffix: observer.resolve_service_name(endpoint(robot, suffix))
                             for suffix in ('cancel_goal', 'get_result')})
            if any(name != endpoint(robot, suffix) for suffix, name in resolved.items()):
                raise ValueError(f'FollowPath supervisor endpoints must not be remapped: {resolved}')
            observer.subscriptions_kept.extend((
                observer.create_subscription(GoalStatusArray, resolved['status'],
                    lambda message, r=robot: self.status(r, message), qos_profile_action_status_default),
                observer.create_subscription(FollowPath.Impl.FeedbackMessage, resolved['feedback'],
                    lambda message, r=robot: self.feedback(r, message), qos_profile_sensor_data),
            ))
            self.cancel_clients[robot] = observer.create_client(CancelGoal, resolved['cancel_goal'])
            self.result_clients[robot] = observer.create_client(self.result_type, resolved['get_result'])
            observer.event('follow_path_endpoints', robot=robot, action_type='nav2_msgs/action/FollowPath',
                           **resolved)

    def status(self, robot, message):
        self.observer.seen(robot + '/follow_path/action_status')
        for entry in message.status_list:
            info, status = entry.goal_info, int(entry.status)
            uuid = bytes(info.goal_id.uuid).hex()
            key = robot, uuid
            self.observed.add(key)
            if status not in self.status_states[key]:
                self.status_states[key].add(status)
                self.observer.event('follow_path_action_status', robot=robot, goal=uuid, status=status,
                    topic=endpoint(robot, 'status'), goal_stamp=[info.stamp.sec, info.stamp.nanosec])
            if status in TERMINAL:
                self.terminals[key].add((status, 'status'))

    def feedback(self, robot, message):
        uuid = bytes(message.goal_id.uuid).hex()
        key = robot, uuid
        count_key = robot + '/follow_path/feedback'
        self.observer.seen(count_key)
        if key not in self.feedback_seen or self.observer.counts[count_key] % 10 == 1:
            self.observer.event('follow_path_action_feedback', robot=robot, goal=uuid,
                topic=endpoint(robot, 'feedback'), remaining=float(message.feedback.distance_to_goal),
                speed=float(message.feedback.speed))
        self.feedback_seen.add(key)
        self.observed.add(key)

    def begin_stop(self):
        self.cancel_outcomes = {}
        self.requests, self.replies, self.results, self.errors = {}, {}, {}, []

    def cancel(self, rows, journal_errors, *, timeout=3.0):
        """Cancel all robot-local FollowPath goals before original lifecycle PAUSE."""
        self.requests, self.replies, self.results, self.errors = _dispatch_records(rows, self.robots)
        self.errors.extend(journal_errors)
        observer = self.observer
        dispatch = set(self.robots)
        pending = {}
        deadline = time.monotonic() + timeout
        while (dispatch or pending) and time.monotonic() < deadline:
            for robot in self.robots:
                client = self.cancel_clients[robot]
                if robot in dispatch and client.service_is_ready():
                    dispatch.remove(robot)
                    try:
                        # The all-zero UUID and stamp cover both direct and BT-owned goals.
                        pending[robot] = client.call_async(self.cancel_type.Request())
                    except Exception as error:
                        self._cancel_outcome(robot, error=str(error))
            completed = [robot for robot, future in pending.items() if future.done()]
            for robot in completed:
                try:
                    response = pending.pop(robot).result()
                    uuids = [bytes(info.goal_id.uuid).hex() for info in response.goals_canceling]
                    self.observed.update((robot, uuid) for uuid in uuids)
                    self._cancel_outcome(robot, return_code=int(response.return_code), goal_ids=uuids)
                except Exception as error:
                    self._cancel_outcome(robot, error=str(error))
            if dispatch or pending:
                observer.stop_zeros()
                self.spin_once(observer, timeout_sec=max(0., min(.02, deadline - time.monotonic())))
        for robot in sorted(dispatch):
            self._cancel_outcome(robot, error='service unavailable')
        for robot, future in pending.items():
            self.cancel_clients[robot].remove_pending_request(future)
            future.cancel()
            self._cancel_outcome(robot, error='service timed out')
        self._request_results()

    def _cancel_outcome(self, robot, **outcome):
        outcome['service'] = endpoint(robot, 'cancel_goal')
        self.cancel_outcomes[robot] = outcome
        self.observer.event('follow_path_cancel_all', robot=robot, **outcome)

    def _owned(self):
        return self.observed | {key for key in self.requests if self.replies.get(key) is not False}

    def _request_results(self):
        # Single nonblocking query per unresolved UUID. UNKNOWN never closes one;
        # the independent status subscription continues through the stop window.
        for robot, uuid in sorted(self._owned() - self.terminals.keys()):
            client = self.result_clients[robot]
            if not client.service_is_ready():
                continue
            request = self.result_type.Request()
            request.goal_id.uuid = list(bytes.fromhex(uuid))
            try:
                future = client.call_async(request)
                future.add_done_callback(lambda done, r=robot, u=uuid: self._result(r, u, done))
            except Exception as error:
                self.observer.event('follow_path_get_result_error', robot=robot, goal=uuid, detail=str(error))

    def _result(self, robot, uuid, future):
        try:
            status = int(future.result().status)
        except Exception as error:
            self.observer.event('follow_path_get_result_error', robot=robot, goal=uuid, detail=str(error))
            return
        if status in TERMINAL:
            self.terminals[robot, uuid].add((status, 'get_result'))
        self.observer.event('follow_path_get_result', robot=robot, goal=uuid, status=status,
                           service=endpoint(robot, 'get_result'))

    def closure(self, authority_stopped):
        owned = self._owned()
        errors = list(self.errors)
        for robot, uuid in sorted(owned | self.results.keys()):
            key = robot, uuid
            if self.replies.get(key) is False:
                errors.append(f'Rejected FollowPath UUID has execution evidence: {robot}/{uuid}')
            raw = {status for status, _ in self.terminals.get(key, ())}
            if key in self.results:
                raw.add(self.results[key])
            if len(raw) > 1:
                errors.append(f'Conflicting FollowPath terminal statuses: {robot}/{uuid}')
        unterminated = owned - self.terminals.keys()
        cancel_ok = all(self.cancel_outcomes.get(r, {}).get('return_code') == self.cancel_type.Response.ERROR_NONE
                        for r in self.robots)
        return dict(closed=bool(authority_stopped and cancel_ok and not unterminated and not errors),
            authority_stopped=bool(authority_stopped), requests=len(self.requests),
            cancel_all=self.cancel_outcomes.copy(), record_errors=errors,
            owned_goals={r: sorted(uuid for robot, uuid in owned if robot == r) for r in self.robots},
            unterminated_UUIDs={r: sorted(uuid for robot, uuid in unterminated if robot == r) for r in self.robots},
            terminal_evidence=[dict(robot=r, uuid=uuid, status=status, source=source)
                for (r, uuid), evidence in sorted(self.terminals.items()) for status, source in sorted(evidence)])


def install(network_runner, *, robots=ROBOTS):
    """Compose the explicit runner in its own process before original main()."""
    robots = tuple(robots)
    if not robots or len(set(robots)) != len(robots) or not set(robots) <= set(ROBOTS):
        raise ValueError('Select unique A0 FollowPath robots from tb1, tb2 and tb3')
    if os.environ.get('NET01_DIRECT_REFERENCE') != '1':
        raise RuntimeError('The FollowPath supervisor requires explicit ROS direct A0')

    original = network_runner.original
    frozen_closure = original.request_closure

    class ScopedActiveGoals(dict):
        """Tag this one observer's original NavigateToPose dictionary."""

    class Observer(network_runner.NetworkObserver):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.follow_path = FollowPathSupervisor(self, robots)
            self.active_goals = ScopedActiveGoals(self.active_goals)
            self.active_goals.follow_path = self.follow_path

        def stop_motion(self):
            self.follow_path.begin_stop()
            return super().stop_motion()

        def call(self, service_type, name, request, timeout=6):
            # The frozen order is authority exit, zeros, three NavigateToPose
            # cancel attempts, PAUSE, then the joint physical/UUID proof.
            if (self.phase == 'stop' and service_type is self.follow_path.cancel_type
                    and name == f'/{ROBOTS[-1]}/navigate_to_pose/_action/cancel_goal'):
                try:
                    return super().call(service_type, name, request, timeout=timeout)
                finally:
                    rows, errors = original.read_controller_records(self.controller_directory)
                    self.follow_path.cancel(rows, errors)
            return super().call(service_type, name, request, timeout=timeout)

    def request_closure(rows, statuses, active, authority_stopped, extra_owned=None, log_errors=()):
        scoped = isinstance(active, ScopedActiveGoals)
        if scoped:
            rows = [row for row in rows if not _is_follow_path(row)]
        closure = frozen_closure(rows, statuses, active, authority_stopped,
                                 extra_owned=extra_owned, log_errors=log_errors)
        if scoped:
            follow_path = active.follow_path.closure(authority_stopped)
            closure['follow_path'] = follow_path
            closure['closed'] = closure['closed'] and follow_path['closed']
        return closure

    original.request_closure = request_closure
    network_runner.NetworkObserver = Observer
