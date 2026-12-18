"""Opt-in A0 R guardian for the original NavigateToPose and FollowPath actions.

The scoped gateway wrapper calls install_gateway() before production main.
The original gateway owns the socket, executor, safety state and shutdown.
HQ imports FollowPathSafetyClient and obtains its endpoint-bound ACK before
sending the original DDS FollowPath goal with that UUID.
"""

import json
import os
from pathlib import Path
import socket
import sys
import time


NET01 = str(Path(__file__).resolve().parents[2] / 'net01')
if NET01 not in sys.path:
    sys.path.insert(0, NET01)

from a0_runtime import ACK_TIMEOUT_S, MAX_FRAME_BYTES, A0LocalStop, SafetyRegistry


VERSION = 'exp03-a0-follow-path-guard-v1'
NAVIGATE = 'navigate_to_pose'
FOLLOW = 'follow_path'
ACTIVE = (1, 2, 3)
TERMINAL = (4, 5, 6)


class FollowPathLocalStop(A0LocalStop):
    def __init__(self, node, robot, session_id, **options):
        from action_msgs.msg import GoalStatusArray
        from nav2_msgs.action import FollowPath
        from rclpy.qos import qos_profile_action_status_default

        super().__init__(node, robot, session_id, **options)
        self.follow_uuids = set()
        self.follow_statuses = {}
        self.follow_revoked = False
        endpoint = f'/tb{robot}/{FOLLOW}/_action'
        self.follow_cancel = node.create_client(self.CancelGoal, endpoint + '/cancel_goal')
        self.follow_result = node.create_client(FollowPath.Impl.GetResultService, endpoint + '/get_result')
        self.follow_status = node.create_subscription(GoalStatusArray, endpoint + '/status',
                                                     self.observe_follow_status, qos_profile_action_status_default)
        self.records.append(dict(kind='exp03_follow_path_guard_applied', version=VERSION, action=FOLLOW,
                                 cancel_service=endpoint+'/cancel_goal', result_service=endpoint+'/get_result',
                                 status_topic=endpoint+'/status'))

    def follow_event(self, kind, uuid, **fields):
        self.records.append(dict(kind=kind, action=FOLLOW, uuid=uuid, monotonic_ns=time.monotonic_ns(), **fields))

    def follow_path_admission(self, uuid):
        if self.follow_revoked:
            return 'guardian_not_permitted'
        if self.owned:
            return 'previous_motion_UUID_unresolved'
        if not (self.follow_cancel.service_is_ready() and self.follow_result.service_is_ready()
                and self.node.count_publishers(self.follow_status.topic_name) > 0):
            return 'follow_path_guard_endpoints_unavailable'
        if not self.register_uuid(uuid):
            return 'guardian_not_permitted'
        self.follow_uuids.add(uuid)
        return None

    def observe_status(self, message):
        # The inherited NavigateToPose topic cannot close a FollowPath UUID.
        statuses = [item for item in message.status_list if bytes(item.goal_info.goal_id.uuid).hex()
                    not in self.follow_uuids]
        super().observe_status(type(message)(status_list=statuses))

    def observe_follow_status(self, message):
        for item in message.status_list:
            uuid = bytes(item.goal_info.goal_id.uuid).hex()
            status = item.status
            if uuid not in self.follow_uuids or status not in (*ACTIVE, *TERMINAL):
                continue
            if self.follow_statuses.get(uuid) != status:
                self.follow_statuses[uuid] = status
                self.follow_event('actual_local_follow_path_status', uuid, status=status)
            if status in TERMINAL:
                self.close_follow(uuid, status)
            elif uuid not in self.terminals:
                # A real status for this registered endpoint is independent
                # acceptance evidence, including after an HQ evidence gap.
                self.owned.add(uuid)
                self.accept_follow(uuid)

    def follow_response(self, uuid, accepted):
        self.follow_event('a0_actual_response_evidence', uuid, accepted=accepted)
        if accepted:
            self.accept_follow(uuid)
        elif uuid not in self.accepted:
            self.owned.discard(uuid)

    def accept_follow(self, uuid):
        if uuid in self.owned:
            self.accepted.add(uuid)
            if self.follow_revoked or self.guard.fault or self.guard.halted:
                self.cancel_owned(uuid)

    def follow_result_evidence(self, uuid, status):
        self.follow_event('a0_actual_result_evidence', uuid, status=status)
        self.close_follow(uuid, status)

    def close_follow(self, uuid, status):
        self.terminals.setdefault(uuid, status)
        self.accepted.discard(uuid)
        self.owned.discard(uuid)

    def stop(self, reason, *, publish_fault=True):
        self.follow_revoked = True
        # One original zero publisher, repeated zero timer and lifecycle pause.
        super().stop(reason, publish_fault=publish_fault)

    def cancel_owned(self, uuid):
        if uuid not in self.follow_uuids:
            return super().cancel_owned(uuid)
        if uuid not in self.accepted or uuid in self.stopped:
            return
        self.stopped.add(uuid)
        request = self.CancelGoal.Request()
        request.goal_info.goal_id.uuid = list(bytes.fromhex(uuid))
        self.follow_event('actual_local_cancel_requested', uuid)
        try:
            future = self.follow_cancel.call_async(request)
        except Exception as error:
            # Keep unresolved ownership, and let the retained stop call pause.
            self.follow_event('actual_local_cleanup_RPC_error', uuid, stage='cancel', error=repr(error))
            return
        self.futures.append(future)
        future.add_done_callback(lambda done: self.follow_cancel_response(uuid, done))

    def follow_cancel_response(self, uuid, done):
        try:
            response = done.result()
            self.follow_event('actual_local_cancel_response', uuid, return_code=response.return_code,
                              goals_canceling=[bytes(goal.goal_id.uuid).hex() for goal in response.goals_canceling])
            request = self.follow_result.srv_type.Request()
            request.goal_id.uuid = list(bytes.fromhex(uuid))
            result = self.follow_result.call_async(request)
        except Exception as error:
            self.follow_event('actual_local_cleanup_RPC_error', uuid, stage='cancel_or_get_result', error=repr(error))
            return
        self.futures.append(result)
        result.add_done_callback(lambda completed: self.follow_get_result(uuid, completed))

    def follow_get_result(self, uuid, done):
        try:
            status = done.result().status
        except Exception as error:
            self.follow_event('actual_local_cleanup_RPC_error', uuid, stage='get_result', error=repr(error))
            return
        self.follow_event('actual_local_GetResult', uuid, status=status)
        if status in TERMINAL:
            self.close_follow(uuid, status)


class FollowPathRegistry(SafetyRegistry):
    def process(self, request):
        action = request.get('action', NAVIGATE)
        robot, uuid, token, kind = (request[key] for key in ('robot', 'uuid', 'token', 'kind'))
        if request['session_id'] != self.session_id or robot not in self.guards:
            raise ValueError('A0 safety session/robot mismatch')
        decoded = bytes.fromhex(uuid) if isinstance(uuid, str) else b''
        if len(decoded) != 16 or uuid != decoded.hex():
            raise ValueError('A0 safety UUID must have 16 bytes in lowercase hex')
        key = (robot, uuid)
        stop = self.guards[robot]
        previous = self.registrations.get(key)
        # Keep the original wire and original service evidence for legacy goals.
        if (action == NAVIGATE and (previous or {}).get('action', NAVIGATE) == NAVIGATE
                and not (kind == 'request' and stop.follow_uuids.intersection(stop.owned))):
            reply = super().process(request)
            if 'action' in request:
                reply['action'] = NAVIGATE
            return reply
        reply = dict(session_id=self.session_id, robot=robot, uuid=uuid, token=token, kind=kind,
                     action=action, ok=False)
        if time.monotonic_ns() >= request['deadline_ns']:
            reply['reason'] = 'expired_safety_request'
        elif action not in (NAVIGATE, FOLLOW):
            reply['reason'] = 'unsupported_action_endpoint'
        elif previous is not None and previous.get('action', NAVIGATE) != action:
            reply['reason'] = 'UUID_action_mismatch'
        elif action == NAVIGATE:
            reply['reason'] = 'previous_motion_UUID_unresolved'
        elif kind == 'request':
            reason = 'duplicate_registration_not_a_send_permit' if previous else stop.follow_path_admission(uuid)
            if reason:
                reply['reason'] = reason
            else:
                self.registrations[key] = dict(token=token, action=FOLLOW, registered_monotonic_ns=time.monotonic_ns())
                reply.update(ok=True, registered=True)
        elif previous is None or previous['token'] != token:
            reply['reason'] = 'unregistered_UUID_or_token'
        elif kind == 'response':
            accepted = request['accepted']
            if type(accepted) is not bool or (accepted and request['accepted_uuid'] != uuid):
                reply['reason'] = 'invalid_actual_response_identity'
            else:
                stop.follow_response(uuid, accepted)
                reply.update(ok=True, event_observed=True)
        elif kind == 'result' and type(request.get('raw_status')) is int and request['raw_status'] in TERMINAL:
            stop.follow_result_evidence(uuid, request['raw_status'])
            reply.update(ok=True, event_observed=True)
        else:
            reply['reason'] = 'unsupported_event_or_nonterminal_result'
        self.event('safety_registration_or_evidence', request=request, reply=reply)
        return reply

    def snapshot(self):
        result = super().snapshot()
        result['follow_path_guard_version'] = VERSION
        return result


class FollowPathSafetyClient:
    """Use the original safety-socket deadline with strict endpoint ACKs."""

    def __init__(self, path, session_id):
        self.path = str(path)
        self.session_id = session_id

    def call(self, row, kind):
        deadline = time.monotonic_ns() + round(ACK_TIMEOUT_S * 1e9)
        identity = dict(session_id=self.session_id, robot=int(row['robot'][2:]), uuid=row['request_uuid'],
                        token=row['token'], kind=kind, action=FOLLOW)
        request = dict(identity, deadline_ns=deadline)
        if kind == 'response':
            request.update(accepted=row['accepted'], accepted_uuid=row['accepted_uuid'])
        elif kind == 'result':
            request['raw_status'] = row['raw_status']
        data = json.dumps(request, separators=(',', ':')).encode() + b'\n'
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(max(0., (deadline - time.monotonic_ns()) / 1e9))
            connection.connect(self.path)
            connection.settimeout(max(0., (deadline - time.monotonic_ns()) / 1e9))
            connection.sendall(data)
            frame = bytearray()
            while b'\n' not in frame:
                connection.settimeout(max(0., (deadline - time.monotonic_ns()) / 1e9))
                chunk = connection.recv(MAX_FRAME_BYTES + 1 - len(frame))
                if not chunk:
                    raise ConnectionError('FollowPath safety ACK missing')
                frame.extend(chunk)
                if len(frame) > MAX_FRAME_BYTES:
                    raise ValueError('Oversize FollowPath safety ACK')
        line, remainder = frame.split(b'\n', 1)
        if remainder:
            raise ValueError('Unexpected trailing FollowPath safety ACK')
        reply = json.loads(line)
        if time.monotonic_ns() >= deadline:
            raise TimeoutError('FollowPath safety ACK deadline elapsed')
        if any(reply.get(key) != value for key, value in identity.items()):
            raise ValueError('FollowPath safety ACK identity or action mismatch')
        return reply


def install_gateway():
    """Install just the two A0 factories in the current scoped R process."""
    if os.environ.get('NET01_DIRECT_REFERENCE') != '1' or os.environ.get('NET01_MODE') != 'A':
        raise ValueError('FollowPath safety requires the opt-in ROS-direct A0 gateway')
    import a0_gateway

    a0_gateway.A0LocalStop = FollowPathLocalStop
    a0_gateway.SafetyRegistry = FollowPathRegistry
