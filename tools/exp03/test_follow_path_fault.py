"""No-simulation tests on the original FollowPath dispatch and action lifecycle."""

from copy import deepcopy
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from action_msgs.msg import GoalStatus

from . import follow_path_fault as fault
from . import test_follow_path_dispatch as baseline


class FollowPathFaultTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original = baseline.build()

    def order(self, mode='pose_loss', deadline=75):
        order = deepcopy(self.original)
        config = dict(version=fault.VERSION, mode=mode, resource='intersection', goal_id='4',
                      trigger_g=55, deadline_g=deadline)
        if mode == 'pose_loss':
            config['duration_sim_s'] = 1.
        order['follow_path_fault'] = config
        return order

    def fixture(self, mode='pose_loss', deadline=75, executing=True):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        order = self.order(mode, deadline)
        config = fault.load_profile(order)
        with patch.object(fault.parent, 'FollowPathDispatch', side_effect=lambda *args: fault.FaultDispatch(*args, config)):
            node = baseline.Headquarters(tmp.name, order)
        node.reserve()
        handle, result = node.accept()
        if executing:
            handle.status = GoalStatus.STATUS_EXECUTING
        return node, bytes(handle.goal_id.uuid).hex(), result

    def receive(self, node, g, seq, **positions):
        node.update_pose(g, seq, **positions)
        node.local_maps['tb1'].header.stamp = baseline.sim_time(g).to_msg()
        node.shared_navigation_maps['tb1'].header.stamp = baseline.sim_time(g).to_msg()
        node.dispatch.monitor()

    def rows(self, node, suffix):
        return node.events_of(fault.PREFIX + suffix)

    def test_pose_withdrawal_leaves_ros_cache_and_uses_existing_tracker_cancel(self):
        node, uuid, result = self.fixture()
        self.receive(node, 58., 580, tb1=(-.58, .08))
        self.assertFalse(self.rows(node, 'injected'))
        self.receive(node, 58.1, 581, tb1=(-.51, .08))
        entered, = node.events_of('exp03_resource_entry')
        injected, = self.rows(node, 'injected')
        self.assertEqual((injected['entry'], injected['uuid']), (entered['sample'], uuid))
        self.assertTrue(injected['coordinate_cache_only'])
        self.assertGreater(injected['forward_progress_m'], .05)
        raw = node.peer_keepout_state
        self.assertIsNone(node.dispatch.fresh())
        self.assertTrue(raw['ready'])
        node.dispatch.monitor()
        self.assertIs(node.peer_keepout_state, raw)
        self.assertFalse(node.cancels)
        self.receive(node, 58.4, 584, tb1=(-.47, .08))
        self.assertFalse(node.cancels)
        self.receive(node, 58.62, 586, tb1=(-.44, .08))
        self.assertEqual(node.cancels, [uuid])
        native, = node.events_of(fault.TRACK_CANCEL)
        event, = self.rows(node, 'cancel_requested')
        self.assertEqual((native['request_uuid'], event['uuid'], event['reason']), (uuid, uuid, 'tracking_input_stale'))
        self.assertTrue(event['underlying_normal_pose_available'] and event['ordinary_map_fresh'])
        result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        terminal, = self.rows(node, 'native_terminal')
        self.assertEqual((terminal['raw_status'], terminal['lease_held'], terminal['a0_terminal_ack']), (5, True, True))
        self.assertEqual(terminal['normal_sample']['occupied_by'], ['tb1'])
        self.receive(node, 59.1, 591, tb1=(-.44, .08))
        self.assertIs(node.dispatch.fresh(), node.peer_keepout_state)
        self.assertTrue(self.rows(node, 'withdrawal_ended'))
        self.assertFalse(node.events_of('exp03_resource_release'))
        self.assertFalse(node.dispatch.eligibility(node.dispatch.goals['5'], node.dispatch.fresh(), node.t))
        self.assertEqual(len(self.rows(node, 'injected')), 1)

    def test_explicit_cancel_needs_distinct_post_entry_progress(self):
        node, uuid, _ = self.fixture('cancel')
        self.receive(node, 58., 580, tb1=(-.58, .08))
        self.receive(node, 58.1, 581, tb1=(-.565, .08))
        self.assertFalse(node.cancels)
        self.receive(node, 58.2, 582, tb1=(-.51, .08))
        self.receive(node, 58.3, 583, tb1=(-.50, .08))
        self.assertEqual(node.cancels, [uuid])
        self.assertFalse(node.events_of(fault.TRACK_CANCEL))
        self.assertIs(node.dispatch.fresh(), node.peer_keepout_state)
        self.assertEqual(len(self.rows(node, 'injected')), 1)

    def test_status_not_executing_misses_without_forcing(self):
        node, _, _ = self.fixture('cancel', deadline=59, executing=False)
        self.receive(node, 58., 580, tb1=(-.58, .08))
        self.receive(node, 58.1, 581, tb1=(-.48, .08))
        self.receive(node, 59.1, 591, tb1=(-.38, .08))
        missed, = self.rows(node, 'missed')
        self.assertEqual(missed['last_ineligible'], 'original_accepted_executing_UUID_unconfirmed')
        self.assertFalse(node.cancels)

    def test_preflight_only_first_crossing_and_bounded_duration(self):
        order = self.order()
        fault.load_profile(order)
        order['follow_path_fault']['goal_id'] = '5'
        with self.assertRaisesRegex(ValueError, 'first direct'):
            fault.load_profile(order)
        order = self.order()
        order['follow_path_fault']['duration_sim_s'] = .25
        with self.assertRaisesRegex(ValueError, 'tracking deadline'):
            fault.load_profile(order)


if __name__ == '__main__':
    unittest.main()
