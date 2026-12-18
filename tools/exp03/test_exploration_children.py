from concurrent.futures import Future
from dataclasses import replace
import json
from types import SimpleNamespace
import unittest

from multi_robot_exploration.allocation import Allocator, JointAction

from .exploration_children import ACTION, FINAL, SCHEMA, ChildLifecycle
from .exploration_segments import CENTER, FRAME, PARK_OFFSET_M, DoorLease, Ownership, Segment, capture_intents


class Safety:
    session_id = 17

    def __init__(self, timeline):
        self.timeline = timeline
        self.calls = []
        self.overrides = {}

    def call(self, row, kind):
        self.timeline.append(('a0', kind, row['request_uuid']))
        self.calls.append((kind, row))
        override = self.overrides.get(kind, {})
        if isinstance(override, Exception):
            raise override
        return dict(dict(session_id=self.session_id, robot=int(row['robot'][2:]), token=row['token'],
                         uuid=row['request_uuid'], action=ACTION, kind=kind, ok=True,
                         **{'registered' if kind == 'request' else 'event_observed': True}), **override)


class Handle:
    def __init__(self, uuid, *, accepted=True):
        self.goal_id = SimpleNamespace(uuid=bytes.fromhex(uuid))
        self.accepted = accepted
        self.result, self.cancel = Future(), Future()
        self.result_calls = self.cancel_calls = 0

    def get_result_async(self):
        self.result_calls += 1
        return self.result

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return self.cancel


class ExplorationChildrenTest(unittest.TestCase):
    def setUp(self):
        self.timeline, self.rows, self.faults, self.sends, self.allocator_events = [], [], [], {}, []
        self.safety = Safety(self.timeline)
        self.allocator = Allocator(('tb1',), emit=self.allocator_events.append)
        self.clock = 40.
        self.allocator.tick(self.clock)

        def send(key, segment):
            self.timeline.append(('dds', key.ht_row_index, key.uuid))
            future = Future()
            self.sends[key] = (segment, future)
            return future

        def record(row):
            self.rows.append(row)
            self.timeline.append(('journal', row['kind'], row['request_uuid']))

        self.lifecycle = ChildLifecycle(self.allocator, self.safety, send=send, record=record,
                                        now=lambda: self.clock, fault=lambda *args: self.faults.append(args))
        self.parent = self.allocator.robots['tb1']
        x, y = CENTER
        self.begin = (x, y-1.4, 0.)
        self.park = (x, y-PARK_OFFSET_M, 0.)
        self.exit = (x, y+PARK_OFFSET_M, 0.)
        self.target = (x+.2, y+1.6)
        observation = dict(decision_id=0, map_version=0, sim_stamp=self.clock, trigger=None,
                           robots=(dict(id='tb1', state='idle', task_token=0, pose=self.begin),),
                           candidates=(dict(robot='tb1', frame=FRAME, position=self.target),),
                           action_mask=((True,),))
        action = JointAction(0, 0, (0,))
        intent, = capture_intents(observation, action, (((x, y-1.4), CENTER, self.target),))
        proposals, rejected = self.allocator.apply(observation, action)
        self.assertFalse(rejected)
        self.owner = Ownership(intent, proposals['tb1'][1])
        self.pre = Segment(self.owner, 'pre_door', (self.begin, self.park), 40., 40.)
        self.crossing = Segment(self.owner, 'crossing', (self.park, (*CENTER, 0.), self.exit), 41., 41.,
                                DoorLease(self.owner, 'H1.1-1'))
        self.final = Segment(self.owner, FINAL, (self.exit, (*self.target, 0.)), 44., 44.)

    def respond(self, key, *, accepted=True, uuid=None):
        handle = Handle(uuid or key.uuid, accepted=accepted)
        self.sends[key][1].set_result(handle)
        return handle

    def test_three_exact_children_under_one_original_frontier(self):
        keys = []
        for index, segment in enumerate((self.pre, self.crossing, self.final)):
            key = self.lifecycle.submit(segment)
            keys.append(key)
            self.assertEqual((key.ht_row_index, key.token), (index, 1))
            self.assertEqual(self.sends[key][0], segment)
            ack_record = ('journal', 'exp03_exploration_child_a0_ack', key.uuid)
            self.assertLess(self.timeline.index(ack_record), self.timeline.index(('dds', index, key.uuid)))
            self.assertIsNone(self.lifecycle.accepted_child('tb1'))
            handle = self.respond(key)
            self.assertEqual(self.lifecycle.accepted_child('tb1'), key)
            if segment.phase != FINAL:
                self.assertEqual((self.parent.state, self.parent.uuid), ('pending', None))
            else:
                self.assertEqual((self.parent.state, self.parent.uuid), ('active', key.uuid))
            self.assertEqual(self.parent.target, self.target)
            handle.result.set_result(SimpleNamespace(status=4))
            self.assertIsNone(self.lifecycle.current('tb1'))
            if segment.phase != FINAL:
                self.assertEqual(self.parent.state, 'pending')
                self.assertEqual(self.allocator.history, [])
                self.assertEqual(self.allocator.visited, [])
        self.assertEqual(len({key.uuid for key in keys}), 3)
        self.assertEqual(self.allocator.visited, [self.target])
        self.assertEqual(self.allocator.history[0]['uuid'], keys[-1].uuid)
        self.assertEqual([e['kind'] for e in self.allocator_events], ['goal_reserved', 'goal_accepted', 'goal_terminal'])
        self.assertFalse(self.faults)
        for row in self.rows:
            self.assertEqual((row['schema'], row['token'], row['session_id']), (SCHEMA, 1, 17))
            self.assertEqual(row['request_uuid'], keys[row['ht_row_index']].uuid)
            self.assertEqual(row['action_endpoint'], '/tb1/follow_path')
            self.assertTrue(json.dumps(row))

    def test_known_registration_denial_and_actual_rejection_close_only_attempt(self):
        self.safety.overrides['request'] = dict(ok=False, registered=False, reason='guardian_not_permitted')
        denied = self.lifecycle.submit(self.pre)
        self.assertNotIn(denied, self.sends)
        self.assertIsNone(self.lifecycle.current('tb1'))
        del self.safety.overrides['request']
        sent = self.lifecycle.submit(self.final)
        self.assertEqual(sent.ht_row_index, denied.ht_row_index + 1)
        handle = self.respond(sent, accepted=False)
        self.assertEqual(handle.result_calls, 0)
        self.assertIsNone(self.lifecycle.current('tb1'))
        self.assertEqual(self.rows[-1]['outcome'], 'rejected')
        self.assertEqual((self.parent.state, self.parent.uuid, self.allocator.history), ('pending', None, []))

    def test_registration_ack_unknown_or_wrong_identity_holds_without_dds(self):
        for override in (TimeoutError('no ACK'), dict(token=2), dict(registered=False),
                         dict(ok=False, reason='duplicate_registration_not_a_send_permit')):
            with self.subTest(override=override):
                self.lifecycle = ChildLifecycle(self.allocator, self.safety,
                                                send=lambda *_: self.fail('DDS before positive ACK'),
                                                record=self.rows.append, now=lambda: self.clock,
                                                fault=lambda *args: self.faults.append(args))
                self.safety.overrides['request'] = override
                key = self.lifecycle.submit(self.pre)
                self.assertEqual(self.lifecycle.current('tb1'), key)
                self.assertEqual(self.faults[-1], (key, 'registration_unresolved'))
                with self.assertRaisesRegex(ValueError, 'unresolved'):
                    self.lifecycle.submit(self.pre)

    def test_late_acceptance_is_acknowledged_and_canceled_on_exact_handle(self):
        key = self.lifecycle.submit(self.final)
        self.assertTrue(self.lifecycle.revoke(key, 'parent deadline'))
        self.assertTrue(self.lifecycle.revoke(key, 'duplicate timer'))
        with self.assertRaisesRegex(ValueError, 'unresolved'):
            self.lifecycle.submit(self.final)
        handle = self.respond(key)
        self.assertEqual((handle.cancel_calls, handle.result_calls), (1, 1))
        self.assertEqual(self.safety.calls[-1], ('response', dict(robot='tb1', token=1, request_uuid=key.uuid,
                                                                accepted=True, accepted_uuid=key.uuid)))
        self.assertIsNone(self.lifecycle.accepted_child('tb1'))
        handle.result.set_result(SimpleNamespace(status=5))
        self.assertEqual((self.parent.state, self.parent.uuid, self.allocator.history), ('pending', None, []))
        successor = self.lifecycle.submit(self.final)
        handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[handle]))
        self.assertEqual(self.rows[-1]['ht_row_index'], key.ht_row_index)
        self.assertEqual(self.rows[-1]['goals_canceling'], [key.uuid])
        self.assertEqual(self.lifecycle.current('tb1'), successor)
        self.assertFalse(self.lifecycle.revoke(key, 'stale owner'))

    def test_exception_after_registration_cannot_reopen_the_send_slot(self):
        attempted = []

        def fail_after_entry(key, segment):
            attempted.append(key)
            raise RuntimeError('DDS submission state unknown')

        self.lifecycle.send = fail_after_entry
        key = self.lifecycle.submit(self.pre)
        self.assertEqual(attempted, [key])
        self.assertEqual(self.faults, [(key, 'send_outcome_unknown')])
        self.assertEqual(self.lifecycle.current('tb1'), key)
        with self.assertRaisesRegex(ValueError, 'unresolved'):
            self.lifecycle.submit(self.pre)
        self.assertEqual([kind for kind, _ in self.safety.calls], ['request'])

    def test_preflight_defers_or_builds_before_a0_and_sending_precedes_dds(self):
        self.assertIsNone(self.lifecycle.submit(self.pre, preflight=lambda _: None))

        def bad_build(_):
            raise ValueError('goal construction failed')

        with self.assertRaisesRegex(ValueError, 'goal construction failed'):
            self.lifecycle.submit(self.pre, preflight=bad_build)
        self.assertIsNone(self.lifecycle.current('tb1'))
        self.assertFalse(self.safety.calls)
        self.assertFalse(self.rows)

        payload = object()

        def build(key):
            self.timeline.append(('build', key.ht_row_index, key.uuid))
            return payload

        key = self.lifecycle.submit(self.pre, preflight=build)
        self.assertIs(self.sends[key][0], payload)
        self.assertEqual(self.timeline, [
            ('build', 0, key.uuid), ('journal', 'exp03_exploration_child_prepared', key.uuid),
            ('a0', 'request', key.uuid), ('journal', 'exp03_exploration_child_a0_ack', key.uuid),
            ('journal', 'exp03_exploration_child_sending', key.uuid), ('dds', 0, key.uuid),
            ('journal', 'exp03_exploration_child_send', key.uuid),
        ])

    def test_response_uuid_mismatch_never_cancels_or_adopts_foreign_handle(self):
        key = self.lifecycle.submit(self.final)
        foreign = self.respond(key, uuid='12' * 16)
        self.assertEqual((foreign.cancel_calls, foreign.result_calls), (0, 0))
        self.assertEqual([kind for kind, _ in self.safety.calls], ['request'])
        self.assertEqual(self.faults, [(key, 'response_uuid_mismatch')])
        self.assertEqual(self.lifecycle.current('tb1'), key)
        self.assertEqual(self.parent.state, 'pending')

    def test_missing_response_ack_revokes_but_actual_result_can_close(self):
        self.safety.overrides['response'] = TimeoutError('response ACK lost')
        key = self.lifecycle.submit(self.final)
        handle = self.respond(key)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertIsNone(self.lifecycle.accepted_child('tb1'))
        handle.result.set_result(SimpleNamespace(status=5))
        self.assertIsNone(self.lifecycle.current('tb1'))
        self.assertEqual(self.faults, [(key, 'response_ack_unconfirmed')])
        self.assertEqual(self.allocator.history, [])

    def test_terminal_needs_real_status_and_matching_a0_ack(self):
        for raw, reason in ((2, 'nonterminal_result'), (4, 'result_ack_unconfirmed')):
            with self.subTest(raw=raw):
                self.setUp()
                key = self.lifecycle.submit(self.final)
                handle = self.respond(key)
                self.safety.overrides['result'] = dict(uuid='32' * 16)
                handle.result.set_result(SimpleNamespace(status=raw))
                self.assertEqual(self.faults, [(key, reason)])
                self.assertEqual(self.lifecycle.current('tb1'), key)
                self.assertIsNone(self.lifecycle.accepted_child('tb1'))
                self.assertEqual(self.allocator.history, [])
                self.assertEqual(handle.cancel_calls, int(raw == 2))
                self.assertEqual([kind for kind, _ in self.safety.calls],
                                 ['request', 'response'] + (['result'] if raw == 4 else []))

    def test_wrong_parent_token_or_final_endpoint_never_registers(self):
        with self.assertRaisesRegex(ValueError, 'original reservation'):
            self.lifecycle.submit(replace(self.pre, owner=replace(self.owner, token=2)))
        with self.assertRaisesRegex(ValueError, 'certified path'):
            self.lifecycle.submit(replace(self.final, waypoints=(self.exit, self.park)))
        self.parent.cancel_requested = True
        with self.assertRaisesRegex(ValueError, 'no longer permits'):
            self.lifecycle.submit(self.pre)
        self.assertEqual(self.safety.calls, [])

    def test_terminal_cannot_finish_a_replaced_parent_uuid(self):
        key = self.lifecycle.submit(self.final)
        handle = self.respond(key)
        self.parent.uuid = '34' * 16
        handle.result.set_result(SimpleNamespace(status=4))
        self.assertEqual(self.faults, [(key, 'parent_terminal_ownership_changed')])
        self.assertEqual(self.parent.uuid, '34' * 16)
        self.assertEqual(self.allocator.history, [])


if __name__ == '__main__':
    unittest.main()
