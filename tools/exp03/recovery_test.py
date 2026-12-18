"""Offline one-shot recovery tests over the frozen allocator and A0 hooks."""

from contextlib import nullcontext
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock
import time
from types import SimpleNamespace
import unittest

from a0_runtime import A0LocalStop, SafetyRegistry, install_hq_record_hook
from fixed_startup import FixedStartupGate
from multi_robot_exploration.allocation import Allocator
import numpy as np

from .recovery_bootstrap import RecoveryDispatch, VERSION, base, load_profile


SESSION = 2026123108
ROBOTS = ('tb1', 'tb2', 'tb3')


def workorder():
    bounds = [-.30, -.30, .30, .30]
    rows = [('4', 'tb1', .86, .11, 55), ('5', 'tb2', -.11, .86, 65), ('6', 'tb1', 1.12, .06, 85)]
    goals = [dict(goal_id=g, robot=r, x=x, y=y, release_g=release) for g, r, x, y, release in rows]
    goals[2]['endpoint_zone'] = [.96, -.12, 1.30, .18]
    return dict(scenario_id='S07-recovery-test', start_g=20, end_g=140, goals=goals,
                resources=[dict(id='intersection', bounds=bounds)],
                resource_leasing=dict(version=base.PROFILE, frame='merge_map',
                                      resources={'intersection': dict(bounds=bounds, goal_ids=['4', '5'])}),
                resource_recovery=dict(version=VERSION, resource='intersection',
                                       after_goal_id='4', goal_id='6', deadline_g=95))


class SafetyFixture:
    """Only transport is stubbed. The original Registry closes owned UUIDs."""

    def __init__(self):
        self.registry = object.__new__(SafetyRegistry)
        self.registry.session_id = SESSION
        self.registry.registrations, self.registry.events = {}, []
        self.registry.guards = {}
        self.missing_ack = set()
        for robot in range(1, 4):
            stop = object.__new__(A0LocalStop)
            stop.guard = SimpleNamespace(may_send_goal=lambda: True, fault=None, halted=False)
            stop.owned, stop.accepted, stop.terminals, stop.records = set(), set(), {}, []
            self.registry.guards[robot] = stop

    def call(self, row, kind):
        request = dict(session_id=SESSION, robot=int(row['robot'][2:]), uuid=row['request_uuid'],
                       token=row['token'], kind=kind, deadline_ns=time.monotonic_ns()+100_000_000)
        for key in ('accepted', 'accepted_uuid', 'raw_status'):
            if key in row:
                request[key] = row[key]
        if (kind, row['token']) in self.missing_ack:
            raise TimeoutError('fixture missing A0 ACK')
        return self.registry.process(request)


class HeadquartersFixture:
    def __init__(self, tmp, order):
        self.rows, self.sends, self.goal_handles = [], [], {}
        self.lock, self.t = RLock(), 55.
        self.local_maps, self.shared_navigation_maps = {}, {}
        self.config, self.decisions = {'episode_decisions': 24}, 0
        self.ledger = SimpleNamespace(call=lambda _: nullcontext())
        self.events = SimpleNamespace(name=str(Path(tmp) / 'allocation-events.jsonl'))
        self.shared_navigation_map_active = True
        self.denied_targets = set()
        self.allocator = Allocator(ROBOTS, lambda robot, x, y: (x, y) not in self.denied_targets, self.record)
        self.allocator.update_map(np.zeros((20, 20)), .25, (-2., -2.), 55.)
        self.peer_keepout_state = None
        self.poses = dict(tb1=(-1.33, .06), tb2=(-.11, -.89), tb3=(-1.6, 2.8))
        path = Path(tmp) / 'workorder.json'
        path.write_text(json.dumps(order))
        goals = base.fixed.load_workorder(path)[2]
        contract = dict(first_decision_ns=25_000_000_000, decision_period_ns=5_000_000_000,
                        decision_permission_end_ns=140_000_000_000)
        self.startup = FixedStartupGate(self, dict(id='test', startup_contract=contract))
        self.send_goal = self.startup.submit
        self.dispatch = RecoveryDispatch(self, self.startup, goals,
                                         lambda kind, **row: self.record(dict(kind=kind, sim=self.t, **row)),
                                         load_profile(order), SESSION)
        self.safety = SafetyFixture()
        install_hq_record_hook(self, self.safety)

    def now(self):
        return self.t

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(self.t * base.fixed.NS)))

    def create_timer(self, period, cb):
        return SimpleNamespace(cancel=lambda: None)

    def local_point(self, robot, target):
        return SimpleNamespace(x=target[0], y=target[1], z=0.), SimpleNamespace(x=0., y=0., z=0., w=1.)

    def record(self, row):
        self.rows.append(json.loads(json.dumps(row)))

    def halt(self, reason):
        self.allocator.stop(reason)

    def dispatch_requested_cancels(self):
        pass

    def send_goal(self, robot, target, token):
        uuid = f'{int(robot[2:]):016x}{token:016x}'
        self.record(dict(kind='rl_actual_nav2_goal_request', robot=robot, token=token, request_uuid=uuid))
        self.sends.append((robot, target, token, uuid))

    def accept(self, robot):
        _, _, token, uuid = next(record for record in reversed(self.sends) if record[0] == robot)
        self.record(dict(kind='rl_actual_nav2_goal_response', robot=robot, token=token,
                         request_uuid=uuid, accepted_uuid=uuid, accepted=True))
        if self.allocator.accepted(robot, token, uuid):
            self.goal_handles[robot] = uuid
        return uuid

    def terminal(self, t, status):
        self.t = t
        robot = 'tb1'
        token = self.allocator.robots[robot].token
        uuid = self.goal_handles.pop(robot)
        self.record(dict(kind='rl_actual_nav2_goal_result', robot=robot, token=token,
                         request_uuid=uuid, raw_status=status))
        self.allocator.tick(t)
        self.allocator.finish(robot, token, {4: 'succeeded', 5: 'canceled', 6: 'aborted'}[status])
        return uuid

    def pose(self, time_g, seq, *, ready=True, **xy):
        self.t = time_g
        self.poses.update(xy)
        stamps = dict.fromkeys(ROBOTS, time_g - .02)
        self.peer_keepout_state = dict(time_contract=base.PEER_TIME_CONTRACT,
             odom_receipt_clock_basis=base.PEER_ODOM_RECEIPT_CLOCK, ready=ready, sequence=seq,
             generated_sim=time_g, odom_stamps=stamps, correction_stamps=stamps, poses=self.poses.copy(),
             mask_from_common=dict.fromkeys(ROBOTS, (0., 0., 0.)), origins=dict.fromkeys(ROBOTS, (-9., -9.)))
        for robot, pose in self.poses.items():
            self.allocator.update_robot(robot, pose, stamps[robot], (0., 0., 0.))
        self.record(dict(kind='gz01_peer_state_received', sim=self.t))

    def decision(self, time_g):
        self.t = time_g
        self.startup.next_slot = round((time_g + 5) * base.fixed.NS)
        return self.dispatch.allocate_common()

    def events_of(self, kind):
        return [row for row in self.rows if row['kind'] == kind]


class RecoveryTest(unittest.TestCase):
    def fixture(self, order=None):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        node = HeadquartersFixture(tmp.name, order or workorder())
        node.pose(55., 550)
        self.assertEqual(list(node.decision(55.)['proposals']), ['tb1'])
        node.accept('tb1')
        node.pose(58.1, 581, tb1=(-.592, .04))
        node.pose(79.1, 791, tb1=(.057, .045))
        return node

    def test_d3_cancel_one_recovery_under_same_lease_then_clear(self):
        node = self.fixture()
        old_uuid = node.terminal(79.16, 5)
        node.pose(85., 850)
        self.assertEqual(list(node.decision(85.)['proposals']), ['tb1'])
        new_uuid = node.accept('tb1')
        self.assertNotEqual(old_uuid, new_uuid)
        self.assertEqual(node.sends[1][1:3], ((1.12, .06), 2))
        self.assertEqual(node.safety.registry.guards[1].terminals[old_uuid], 5)
        old, new = node.events_of('exp03_resource_bind')
        self.assertEqual((old['lease_id'], new['lease_id']), ('intersection:1', 'intersection:1'))
        attempt, = node.events_of('exp03_recovery_attempted')
        self.assertEqual((attempt['original_uuid'], attempt['original_raw_status']), (old_uuid, 5))
        self.assertEqual(attempt['sample']['occupied_by'], ['tb1'])
        node.pose(91., 910, tb1=(.95, .06))
        self.assertFalse(node.events_of('exp03_resource_release'))
        node.terminal(91., 4)
        for i in range(1, 4):
            node.pose(91. + i/10, 910 + i)
        release, = node.events_of('exp03_resource_release')
        self.assertEqual((release['uuid'], release['goal_chain']), (new_uuid, ['4', '6']))
        node.pose(95., 950)
        self.assertEqual(list(node.decision(95.)['proposals']), ['tb2'])

    def test_success_and_clear_skips_optional_leg(self):
        node = self.fixture()
        node.terminal(79.16, 4)
        for i in range(2, 5):
            node.pose(79. + i/10, 790+i, tb1=(.75, .04))
        self.assertTrue(node.events_of('exp03_recovery_skipped'))
        node.pose(85., 850)
        self.assertEqual(list(node.decision(85.)['proposals']), ['tb2'])
        self.assertFalse(node.events_of('exp03_recovery_attempted'))

    def test_missing_registry_ack_stale_or_nonowner_occupancy_blocks_recovery(self):
        for condition in ('unknown_original_result', 'stale', 'intruder'):
            with self.subTest(condition=condition):
                node = self.fixture()
                if condition == 'unknown_original_result':
                    node.safety.missing_ack.add(('result', 1))
                node.terminal(79.16, 5)
                if condition == 'stale':
                    node.pose(84., 840)
                elif condition == 'intruder':
                    node.pose(85., 850, tb2=(0., -.3))
                else:
                    node.pose(85., 850)
                self.assertFalse(node.decision(85.)['proposals'])
                self.assertFalse(node.events_of('exp03_recovery_attempted'))
                self.assertIn('intersection', node.dispatch.leases)

    def test_rejected_reservation_is_single_attempt_and_retains_lease(self):
        node = self.fixture()
        node.terminal(79.16, 6)
        node.denied_targets.add((1.12, .06))
        for t in (85., 90., 95., 100.):
            node.pose(t, int(t*10))
            self.assertFalse(node.decision(t)['proposals'])
        self.assertEqual(len(node.events_of('exp03_recovery_attempted')), 1)
        self.assertEqual(len(node.sends), 1)
        self.assertIn('intersection', node.dispatch.leases)

    def test_uncertain_recovery_result_or_still_inside_retains(self):
        for inside in (False, True):
            with self.subTest(inside=inside):
                node = self.fixture()
                node.terminal(79.16, 5)
                node.pose(85., 850)
                node.decision(85.)
                node.accept('tb1')
                if not inside:
                    node.safety.missing_ack.add(('result', 2))
                node.terminal(90., 6)
                for i in range(1, 4):
                    node.pose(90. + i/10, 900+i, tb1=(.10 if inside else .98, .0))
                self.assertFalse(node.decision(95.)['proposals'])
                self.assertFalse(node.events_of('exp03_resource_release'))
                self.assertEqual(len(node.events_of('exp03_recovery_attempted')), 1)


if __name__ == '__main__':
    unittest.main()
