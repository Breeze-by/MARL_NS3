"""Cross-check the leased NavigateToPose against A0, relay and Gazebo records."""

from collections import defaultdict
import unittest

from tools.exp03.rooms_compare import drive_metrics, nav_history, nav_release
from tools.exp03.exploration_segments import BOUNDS, CENTER


class DriverTiming(unittest.TestCase):
    def test_clip_driver_intervals_and_reset_transitions_per_uuid(self):
        journal = [dict(kind='rl_actual_nav2_goal_response', robot='tb1', token=i, request_uuid=uid,
                        accepted=True, accepted_uuid=uid, sim=g)
                   for i, uid, g in ((1, 'a', .5), (2, 'b', 3.))]
        journal.append(dict(kind='rl_actual_nav2_goal_result', robot='tb1', token=1, request_uuid='a',
                            raw_status=5, sim=2.5))
        samples = [dict(robot='tb1', driver_sim=g, target_x=x, target_rot=w)
                   for g, x, w in [(0, 0, .5), (1, 0, 0), (2, .1, 0), (3, 0, 0), (4, .1, 0)]]
        drive = drive_metrics(journal, samples, (0, 3.5))
        self.assertEqual(drive['total'], dict(active_s=2.5, observed_s=2.5, zero_s=1.5,
                                              zero_fraction=.6, nonzero_to_zero=1))
        self.assertEqual(drive['robots']['tb1']['first_accepted']['outcome'], 'canceled')


class NavigationLease(unittest.TestCase):
    def setUp(self):
        uid = 'a' * 32
        owner = dict(session_id=7, robot='tb1', token=2, lease_id='L', execution='nav_lease')
        self.events = [dict(owner, kind='exp03_h11_lease_acquired', sim=1.)]
        owner.update(uuid=uid)
        self.events.extend([dict(owner, kind='exp03_h11_nav_accepted', sim=1.1),
                            dict(owner, kind='exp03_h11_nav_terminal', sim=3., raw_status=4)])
        self.release = dict(owner, kind='exp03_h11_lease_released', sim=3.4, direction=1,
                            crossed=True, raw_status=4, entry_g=1.6,
                            clear_samples=[dict(stamps=[t, t]) for t in (3.1, 3.2, 3.3)])
        self.events.append(self.release)
        self.actions = defaultdict(list)
        self.registry = dict(session_id=7, events=[])
        for role, g, extra in [('request', 1., {}), ('response', 1.1, dict(accepted=True, accepted_uuid=uid)),
                               ('result', 3., dict(raw_status=4))]:
            identity = dict(robot=1, token=2, uuid=uid, session_id=7, kind=role)
            ack = dict(identity, ok=True, registered=role == 'request', event_observed=role != 'request')
            self.registry['events'].append(dict(request=dict(identity, **extra), reply=ack))
            kind = 'rl_actual_nav2_goal_' + role
            self.actions['tb1', 2, uid].extend([
                dict(kind=kind, sim=g, **extra),
                dict(kind='a0_safety_ack', original_kind=kind, not_dispatched=False, safety_ack=ack, sim=g)])
        self.drives = defaultdict(list, {('tb1', uid, 'L', 7): [1.25]})
        self.door = dict(bounds=BOUNDS, base_in_region={'tb1': dict(intervals_g=[[1.8, 2.2]])})
        x, y = CENTER
        self.tracks = {'tb1': {i/10: (x, y + (i-20) * .15, 0.) for i in range(11, 35)}}
        for peer, offset in (('tb2', -2.), ('tb3', 2.)):
            self.tracks[peer] = {t: (x + offset, y, 0.) for t in self.tracks['tb1']}

    def verified(self):
        history = nav_history(self.events, self.actions, self.registry, self.drives, 4.)
        return nav_release(self.release, history, self.door, self.tracks, .43, .3)['verified_crossing']

    def test_terminal_held_then_continued(self):
        uid = self.release['uuid']
        self.events.pop()
        self.events[2]['raw_status'] = 5
        self.actions['tb1', 2, uid][-2]['raw_status'] = 5
        self.registry['events'][-1]['request']['raw_status'] = 5
        held = nav_history(self.events, self.actions, self.registry, self.drives, 4.)['L']
        self.assertEqual(held['disposition'], 'held_at_cutoff')
        self.assertEqual(held['observed_post_terminal_hold_s'], 1.)
        self.assertTrue(held['verified_terminal'])
        self.events.append(dict(self.events[2], kind='exp03_h11_lease_continued', sim=4.,
                                released_to_idle=False, successor_lease_id='M', successor_token=3))
        self.events.append(dict(self.events[0], sim=4., token=3, lease_id='M',
                                predecessor_lease_id='L', predecessor_uuid=uid))
        self.events.append(dict(self.events[1], sim=4.1, token=3, lease_id='M', uuid='b' * 32))
        history = nav_history(self.events, self.actions, self.registry, self.drives, 5.)
        self.assertEqual(history['L']['disposition'], 'continued')
        self.assertTrue(history['M']['verified_predecessor'])
        self.assertFalse(history['M']['verified_terminal'])
        self.assertFalse(history['M']['forwarded_same_uuid'])
        self.events[-1]['uuid'] = uid
        self.assertFalse(nav_history(self.events, self.actions, self.registry, self.drives, 5.)['M']['verified_predecessor'])

    def test_release_must_match_registry_session(self):
        self.release['session_id'] = 8
        self.assertFalse(self.verified())

    def test_observed_transit_both_directions(self):
        self.assertTrue(self.verified())
        self.release['direction'] = -1
        self.assertFalse(self.verified())
        for t, (x, y, _) in self.tracks['tb1'].items():
            self.tracks['tb1'][t] = (x, 2 * CENTER[1] - y, 0.)
        self.assertTrue(self.verified())

    def test_failed_or_unconfirmed_action(self):
        self.release['raw_status'] = 5
        self.assertFalse(self.verified())
        self.release['raw_status'] = 4
        self.registry['events'][1]['request']['accepted_uuid'] = 'b' * 32
        self.assertFalse(self.verified())

    def test_unrelated_forward(self):
        self.drives.clear()
        self.drives['tb1', self.release['uuid'], 'other', 7] = [1.3]
        self.assertFalse(self.verified())

    def test_graze_and_uncleared_exit(self):
        self.tracks['tb1'][2.] = (BOUNDS[0] - .05, CENTER[1], 0.)
        self.assertFalse(self.verified())
        self.tracks['tb1'][2.] = (*CENTER, 0.)
        self.tracks['tb1'][3.4] = (CENTER[0], CENTER[1] + .8, 0.)
        self.assertFalse(self.verified())

    def test_no_fresh_clearance(self):
        self.release['clear_samples'][0]['stamps'][1] = 3.
        self.assertFalse(self.verified())

    def test_peer_in_staging_pocket(self):
        self.tracks['tb2'][2.] = (CENTER[0], CENTER[1] - .8, 0.)
        self.assertFalse(self.verified())
