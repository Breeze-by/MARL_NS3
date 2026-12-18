"""Scoped FollowPath child ownership for a single original frontier token.

Supply the HQ RLock, original allocator, FollowPathSafetyClient, simulation
clock and a dedicated journal sink. `send(key, payload)` submits the certified
path with key.uuid and returns a ROS-style SendGoal future. Its handle exposes
the usual accepted/goal_id/get_result_async/cancel_goal_async methods. The
caller owns path certification, startup permission, progress and motion gates,
lease release and stopping on `fault(key, reason)`. Route journal rows directly
to a sink, without the legacy rl_actual_nav2_goal_* callback chain.
"""

from dataclasses import dataclass
from threading import RLock
from typing import TYPE_CHECKING
from uuid import uuid4

from .exploration_segments import FRAME, RESOURCE, Segment
from .resource_leasing import ROBOTS

if TYPE_CHECKING:
    from .follow_path_guard import FollowPathSafetyClient


SCHEMA = 'exp03-exploration-child-v1'
ACTION = 'follow_path'
FINAL = 'final'
TERMINAL = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}


@dataclass(frozen=True)
class ChildKey:
    ht_row_index: int
    robot: str
    token: int
    uuid: str


@dataclass
class _Child:
    key: ChildKey
    segment: Segment
    handle: object = None
    accepted_ack: bool = False
    parent_accepted: bool = False
    revoked: bool = False
    cancel_sent: bool = False
    faulted: bool = False


class ChildLifecycle:
    """One unresolved child per robot, with distinct UUIDs under one token."""

    def __init__(self, allocator, safety: 'FollowPathSafetyClient', *, send, record, now, fault, lock=None):
        self.allocator = allocator
        self.safety = safety
        self.send, self.record, self.now, self.fault = send, record, now, fault
        self.lock = lock if lock is not None else RLock()
        self._rows = []
        self._current = {}

    def current(self, robot):
        """Identity remains current until real closure, even after revocation."""
        with self.lock:
            row = self._current.get(robot)
            return row.key if row is not None else None

    def accepted_child(self, robot):
        """Return ACKed live ownership for a separate execution/pose gate."""
        with self.lock:
            row = self._current.get(robot)
            if row is not None and row.accepted_ack and self._permitted(row):
                return row.key
            return None

    def _event(self, row, phase, **fields):
        key, segment = row.key, row.segment
        intent = segment.owner.intent
        self.record(dict(schema=SCHEMA, kind='exp03_exploration_child_' + phase, sim=self.now(),
                         session_id=self.safety.session_id, ht_row_index=key.ht_row_index,
                         robot=key.robot, token=key.token, request_uuid=key.uuid, action=ACTION,
                         action_endpoint=f'/{key.robot}/{ACTION}', phase=segment.phase,
                         decision_id=intent.decision_id, map_version=intent.map_version,
                         resource=RESOURCE, lease_id=segment.lease.lease_id if segment.lease else None,
                         **fields))

    def _permitted(self, row):
        key = row.key
        state = self.allocator.robots[key.robot]
        expected = ('active', key.uuid) if row.parent_accepted else ('pending', None)
        return (not self.allocator.halted and not state.cancel_requested and not row.revoked
                and (state.state, state.uuid) == expected and state.token == key.token
                and state.target == row.segment.owner.intent.target)

    def _ack(self, row, kind, **fields):
        key = row.key
        # FollowPathSafetyClient serializes the unchanged A0 endpoint contract.
        try:
            ack = self.safety.call(dict(robot=key.robot, token=key.token, request_uuid=key.uuid,
                                        **fields), kind)
            expected = dict(session_id=self.safety.session_id, robot=int(key.robot[2:]), uuid=key.uuid,
                            token=key.token, kind=kind, action=ACTION)
            positive = 'registered' if kind == 'request' else 'event_observed'
            if (not isinstance(ack, dict)
                    or any(type(ack.get(k)) is not type(v) or ack[k] != v for k, v in expected.items())
                    or type(ack.get('ok')) is not bool or (ack['ok'] and ack.get(positive) is not True)):
                raise ValueError('A0 ACK identity or disposition mismatch')
        except (OSError, ValueError, AttributeError) as error:
            self._event(row, 'a0_ack', evidence_kind=kind, disposition='unknown', detail=repr(error))
            return None
        self._event(row, 'a0_ack', evidence_kind=kind, disposition='accepted' if ack['ok'] else 'denied', ack=ack)
        return ack

    def _close(self, row, outcome):
        del self._current[row.key.robot]
        self._event(row, 'closed', outcome=outcome)

    def _fault(self, row, reason, **fields):
        row.revoked = True
        self._event(row, 'fault', reason=reason, **fields)
        first = not row.faulted
        row.faulted = True
        self._cancel_handle(row)
        if first:
            self.fault(row.key, reason)

    def submit(self, segment, *, preflight=None):
        """Register and submit one certified Segment under its original reservation.

        `preflight(key)` may build the send payload or return None to defer
        before registration. The default payload is the certified segment.
        A returned key identifies the attempt, including admission denials and
        unknown outcomes. Only `send` evidence confirms entry to DDS submission.
        """
        if not isinstance(segment, Segment):
            raise ValueError('Expected a certified exploration Segment')
        owner = segment.owner
        intent = owner.intent
        if (intent.robot not in ROBOTS
                or type(owner.token) is not int or owner.token != intent.observed_token + 1
                or intent.choice < 0 or intent.target is None
                or segment.frame != FRAME or segment.resource != RESOURCE
                or segment.phase not in ('pre_door', 'crossing', FINAL) or len(segment.waypoints) < 2
                or (segment.phase == 'crossing' and segment.lease is None)
                or (segment.lease is not None and (segment.lease.owner != owner or not segment.lease.lease_id))
                or (segment.phase == FINAL and segment.waypoints[-1][:2] != intent.target)):
            raise ValueError('Child requires a valid original reservation, phase and certified path')
        with self.lock:
            if intent.robot in self._current:
                raise ValueError('Previous child UUID unresolved')
            key = ChildKey(len(self._rows), intent.robot, owner.token, uuid4().hex)
            row = _Child(key, segment)
            if not self._permitted(row):
                raise ValueError('Original frontier reservation no longer permits motion')
            payload = segment if preflight is None else preflight(key)
            if payload is None:
                return None
            self._rows.append(row)
            self._current[key.robot] = row
            self._event(row, 'prepared', frame=segment.frame, waypoints=segment.waypoints,
                        parent_target=intent.target, pose_g=segment.pose_g, checked_g=segment.checked_g,
                        tube_radius_m=segment.tube_radius_m, goal_tolerance_m=segment.goal_tolerance_m)
            ack = self._ack(row, 'request')
            if ack is None or ack.get('reason') == 'duplicate_registration_not_a_send_permit':
                self._fault(row, 'registration_unresolved')
            elif not ack['ok']:
                self._close(row, 'registration_denied')
            elif not self._permitted(row):
                self._fault(row, 'permission_revoked_after_registration')
            else:
                self._event(row, 'sending')
                try:
                    future = self.send(key, payload)
                except Exception as error:
                    self._fault(row, 'send_outcome_unknown', detail=repr(error))
                else:
                    self._event(row, 'send')
                    future.add_done_callback(lambda done: self._response(row, done))
            return key

    def _response(self, row, future):
        with self.lock:
            key = row.key
            if self._current.get(key.robot) is not row:
                return
            try:
                handle = future.result()
                accepted = handle.accepted
                uuid = bytes(handle.goal_id.uuid).hex() if accepted else None
            except Exception as error:
                self._fault(row, 'response_outcome_unknown', detail=repr(error))
                return
            self._event(row, 'response', accepted=accepted, accepted_uuid=uuid)
            if type(accepted) is not bool or (accepted and uuid != key.uuid):
                self._fault(row, 'response_uuid_mismatch')
                return
            if accepted:
                row.handle = handle
            ack = self._ack(row, 'response', accepted=accepted, accepted_uuid=uuid)
            if not ack or not ack['ok']:
                self._fault(row, 'response_ack_unconfirmed')
            elif not accepted:
                self._close(row, 'rejected')
            elif not self._permitted(row):
                self.revoke(key, 'late_acceptance')
            else:
                row.accepted_ack = True
                if row.segment.phase == FINAL:
                    row.parent_accepted = self.allocator.accepted(key.robot, key.token, key.uuid)
                    if row.parent_accepted:
                        self._event(row, 'parent_accepted')
                    else:
                        self._fault(row, 'parent_acceptance_failed')
            if accepted:
                try:
                    result = handle.get_result_async()
                except Exception as error:
                    self._fault(row, 'result_request_failed', detail=repr(error))
                else:
                    result.add_done_callback(lambda done: self._result(row, done))

    def revoke(self, key, reason):
        """Revoke only this attempt. An accepted late response is still canceled."""
        with self.lock:
            row = self._current.get(key.robot)
            if row is None or row.key != key:
                return False
            if not row.revoked:
                row.revoked = True
                self._event(row, 'revoked', reason=reason)
            self._cancel_handle(row)
            return True

    def _cancel_handle(self, row):
        if row.handle is None or row.cancel_sent:
            return
        row.cancel_sent = True
        try:
            future = row.handle.cancel_goal_async()
        except Exception as error:
            self._fault(row, 'cancel_request_failed', detail=repr(error))
            return
        self._event(row, 'cancel_sent')
        future.add_done_callback(lambda done: self._cancel_response(row, done))

    def _cancel_response(self, row, future):
        with self.lock:
            try:
                reply = future.result()
                uuids = [bytes(item.goal_id.uuid).hex() for item in reply.goals_canceling]
            except Exception as error:
                if self._current.get(row.key.robot) is row:
                    self._fault(row, 'cancel_response_unknown', detail=repr(error))
                return
            self._event(row, 'cancel_response', return_code=reply.return_code, goals_canceling=uuids)

    def _result(self, row, future):
        with self.lock:
            key = row.key
            if self._current.get(key.robot) is not row:
                return
            try:
                status = future.result().status
            except Exception as error:
                self._fault(row, 'result_outcome_unknown', detail=repr(error))
                return
            self._event(row, 'result', raw_status=status)
            if type(status) is not int or status not in TERMINAL:
                self._fault(row, 'nonterminal_result')
                return
            row.handle = None  # Real terminal seen. A missing ACK still holds the row.
            ack = self._ack(row, 'result', raw_status=status)
            if not ack or not ack['ok']:
                self._fault(row, 'result_ack_unconfirmed')
                return
            if row.parent_accepted:
                state = self.allocator.robots[key.robot]
                if ((state.state, state.token, state.uuid, state.target)
                        == ('active', key.token, key.uuid, row.segment.owner.intent.target)
                        and self.allocator.finish(key.robot, key.token, TERMINAL[status])):
                    self._event(row, 'parent_finished', raw_status=status, status=TERMINAL[status])
                else:
                    self._fault(row, 'parent_terminal_ownership_changed')
            self._close(row, 'terminal')
