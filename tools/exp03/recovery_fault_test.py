"""Exercise the one-shot S07 fixture cancellation through frozen HQ ownership."""

from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from action_msgs.msg import GoalStatus
from ros_policy import CheckpointHeadquarters

from . import recovery_test as fixtures
from .recovery_fault_bootstrap import CONDITION, PREFIX, VERSION, RecoveryFaultDispatch, load_profile


def workorder():
    order = fixtures.workorder()
    order['motion_holds'] = dict(version='exp02-motion-hold-v1', robots=['tb1'],
                                 holds=[dict(id='s07-tb1', robot='tb1', goal_id='4', resource='intersection',
                                             start_g=59.5, release_g=69.)])
    order['resource_recovery_fault'] = dict(version=VERSION, resource='intersection', goal_id='4',
                                            trigger_g=70, deadline_g=71)
    return order


class FaultHQ(fixtures.HeadquartersFixture):
    dispatch_requested_cancels = CheckpointHeadquarters.dispatch_requested_cancels

    def __init__(self, tmp, order):
        self.cancels, self.canceled_handles = [], {}
        profile = load_profile(order)

        def make(node, startup, goals, record, parent, session):
            return RecoveryFaultDispatch(node, startup, goals, record, profile, session)

        with patch.object(fixtures, 'RecoveryDispatch', make):
            super().__init__(tmp, order)

    def create_subscription(self, _type, topic, callback, qos):
        return callback

    def accept(self, robot):
        uuid = super().accept(robot)
        handle = SimpleNamespace(accepted=True, status=GoalStatus.STATUS_EXECUTING,
                                 goal_id=SimpleNamespace(uuid=bytes.fromhex(uuid)))

        def cancel_goal_async():
            self.cancels.append((robot, uuid, self.t, self.allocator.robots[robot].condition))
            self.canceled_handles[robot] = uuid

        handle.cancel_goal_async = cancel_goal_async
        self.goal_handles[robot] = handle
        return uuid

    def terminal(self, t, status):
        if 'tb1' in self.goal_handles:
            self.goal_handles['tb1'] = bytes(self.goal_handles['tb1'].goal_id.uuid).hex()
        else:
            self.goal_handles['tb1'] = self.canceled_handles.pop('tb1')
        return super().terminal(t, status)


class RecoveryFaultTest(unittest.TestCase):
    def fixture(self, *, accept=True, ack=True):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        hq = FaultHQ(temp.name, workorder())
        hq.pose(55., 550)
        hq.decision(55.)
        if not ack:
            hq.safety.missing_ack.add(('response', 1))
        if accept:
            hq.accept('tb1')
        hq.pose(58.1, 581, tb1=(-.592, .04))
        hq.pose(69.9, 699, tb1=(-.16, .045))
        return hq

    def test_original_cancel_once_and_only_real_result_allows_same_lease_continuation(self):
        hq = self.fixture()
        self.assertFalse(hq.cancels)
        for g, sequence in ((70., 700), (70.1, 701), (71., 710), (71.1, 711)):
            hq.pose(g, sequence)
            hq.dispatch.monitor()
        _, uuid, g, condition = hq.cancels[0]
        self.assertEqual((len(hq.cancels), g, condition), (1, 70., CONDITION))
        row, = hq.events_of(PREFIX+'cancel_requested')
        self.assertEqual((row['uuid'], row['lease_id'], row['sample']['occupied_by']), (uuid, 'intersection:1', ['tb1']))
        self.assertEqual(hq.allocator.robots['tb1'].state, 'active')
        self.assertFalse(hq.events_of(PREFIX+'original_terminal'))
        hq.pose(85., 850)
        self.assertFalse(hq.decision(85.)['proposals'])
        hq.terminal(85.1, 5)
        terminal, = hq.events_of(PREFIX+'original_terminal')
        self.assertEqual((terminal['uuid'], terminal['raw_status'], terminal['a0_terminal_ack']), (uuid, 5, True))
        hq.pose(90., 900)
        self.assertEqual(list(hq.decision(90.)['proposals']), ['tb1'])
        self.assertNotEqual(hq.sends[-1][3], uuid)
        self.assertEqual(hq.events_of('exp03_recovery_attempted')[0]['lease_id'], 'intersection:1')

    def test_absent_ack_wrong_handle_idle_and_stale_pose_miss_without_cancel(self):
        for reason in ('ack', 'handle', 'pending', 'stale', 'other_cancel', 'fault'):
            with self.subTest(reason=reason):
                hq = self.fixture(accept=reason != 'pending', ack=reason != 'ack')
                if reason == 'handle':
                    hq.goal_handles['tb1'].goal_id.uuid = bytes(16)
                elif reason == 'other_cancel':
                    hq.allocator.robots['tb1'].cancel_requested = True
                elif reason == 'fault':
                    hq.dispatch.guard_fault(SimpleNamespace(data=f'{{"session_id":{fixtures.SESSION}}}'))
                hq.pose(70., 700, ready=reason != 'stale')
                hq.pose(71., 710, ready=reason != 'stale')
                hq.pose(71.01, 711)
                self.assertFalse(hq.cancels)
                self.assertEqual(len(hq.events_of(PREFIX+'missed')), 1)
                self.assertFalse(hq.events_of(PREFIX+'cancel_requested'))

    def test_preflight_rejects_long_hold_and_outside_trigger(self):
        order = workorder()
        load_profile(order)
        order['motion_holds']['holds'][0]['release_g'] = 78.5
        with self.assertRaisesRegex(ValueError, 'unchanged'):
            load_profile(order)
        order = workorder()
        order['resource_recovery_fault']['deadline_g'] = 71.5
        with self.assertRaisesRegex(ValueError, 'trigger window'):
            load_profile(order)


if __name__ == '__main__':
    unittest.main()
