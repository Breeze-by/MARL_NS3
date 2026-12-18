"""Focused synthetic fixtures for the offline C1 audit."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools.exp03 import analyze


BOX = [-.3, -.3, .3, .3]
R = 'intersection'
WINDOW = [20, 140]


def workorder(chains):
    tasks = [dict(robot='tb1' if g in ('4', '6') else 'tb2', goal_id=g,
                  x=1, y=1, release_g=55) for chain in chains for g in chain]
    return dict(resources=[dict(id=R, bounds=BOX)], goals=tasks,
                resource_leasing=dict(version='exp03-resource-lease-v1', frame='merge_map',
                                      resources={R: dict(bounds=BOX, goal_chains=chains)}))


def event(kind, g, robot='tb1', goal='4', lease='L1', **fields):
    return dict(kind=analyze.PREFIX + kind, sim=g, resource=R, robot=robot,
                goal_id=goal, lease_id=lease, **fields)


def task(robot, goal, token, uuid, request, terminal):
    return dict(robot=robot, goal_id=goal, token=token, uuid=uuid, request_g=request,
                accepted_g=request+.01, terminal_g=terminal, observed_terminal='succeeded',
                outcome='succeeded')


def native_journal(rows, *tasks):
    for t in tasks:
        keys = dict(robot=t['robot'], token=t['token'], request_uuid=t['uuid'])
        rows += [dict(kind='rl_actual_nav2_goal_request', sim=t['request_g'], **keys),
                 dict(kind='a0_safety_ack', sim=t['request_g'],
                      original_kind='rl_actual_nav2_goal_request', not_dispatched=False,
                      safety_ack=dict(registered=True), **keys),
                 dict(kind='rl_actual_nav2_goal_response', sim=t['accepted_g'], accepted=True,
                      accepted_uuid=t['uuid'], **keys),
                 dict(kind='rl_actual_nav2_goal_result', sim=t['terminal_g'],
                      raw_status={'succeeded': 4, 'canceled': 5, 'aborted': 6}[t['observed_terminal']], **keys)]
    return sorted(rows, key=lambda r: r['sim'])


def with_release(rows, order, first, last, entry_g, clear_times):
    def sample(i, g, occupied=False):
        return dict(peer_sequence=i, xy=[0, 0] if occupied else [.8, 0], odom_g=g,
                    generated_g=g, footprint_gap_m=-.3 if occupied else .2,
                    occupied_by=['tb1'] if occupied else [])
    entry = sample(1, entry_g, True)
    clear = [sample(i + 10, g) for i, g in enumerate(clear_times)]
    profile = analyze.claimed_resources(order)
    owner = dict(robot=last['robot'], goal=last['goal_id'], token=last['token'], uuid=last['uuid'])
    rows += [event('profile', 20, resources=profile, max_pose_age_sim_s=.25, max_clear_gap_sim_s=.25,
                   required_clear_samples=3, conservative_radius_m=.3),
             event('entry', entry_g, goal=first['goal_id'], sample=entry),
             *(event('clear', s['odom_g'], sample=s, clear_count=i, **owner)
               for i, s in enumerate(clear, 1)),
             event('release', clear_times[-1], entry=entry, terminal_g=last['terminal_g'],
                   terminal='succeeded', clear_samples=clear, **owner)]
    return rows


class LeaseAuditTest(unittest.TestCase):
    def test_ready_identifies_c2_only_with_the_sealed_cbs_plan(self):
        ready = dict(exp03=dict(variant='C2'))
        order = workorder([['4'], ['5']])
        with self.assertRaisesRegex(ValueError, 'conflict-based-search'):
            analyze.coordination_variant(order, ready)
        order['exp03_discrete_plan'] = dict(algorithm='conflict-based-search')
        self.assertEqual(analyze.coordination_variant(order, ready), 'C2')
        self.assertEqual(analyze.coordination_variant({}, dict(exp03=dict(variant='C1'))), 'C1')
        self.assertIsNone(analyze.coordination_variant({}, {}))

    def test_c2_compares_to_shared_c1_runtime_and_simultaneous_c0(self):
        order = workorder([['4'], ['5']])
        order['exp03_discrete_plan'] = dict(graph={'west': [R]}, tasks={'4': ['west', R]})
        ready = dict(world_sha256='world', common_start_xy_yaw=[[0, 0, 0]],
                     fixed_seeds=dict(physics_seed=1), network=dict(ros_delay=dict(condition='A0')),
                     expected_effective_robot_sha256='robot', navigation_condition='v2', selection_condition='plain')
        qualified = dict(eligible_for_monitored_stream_comparison=True,
                         eligible_for_native_stream_comparison=True)
        common = dict(window_g=WINDOW, original=dict(qualification=qualified),
                      recorded_source_bindings=dict.fromkeys(analyze.COMMON_LEASE_SOURCES, 'same-runtime'))
        profile = analyze.claimed_resources(order)
        c1 = dict(common, arm='C1', case_id='c1', c1=dict(profile=profile))
        c2 = dict(common, arm='C2', case_id='c2',
                  c2=dict(profile={R: dict(bounds=BOX, goal_chains=[['5'], ['4']])}))
        simultaneous = dict(common, arm='EXP-02 reference', case_id='simultaneous')
        current = (c2, order, ready)
        pair = analyze.design_comparison(current, (c1, order, ready))
        self.assertEqual(pair['contrast'], 'coordination_variant')
        self.assertTrue(pair['original_paired_eligibility']['monitored'])
        self.assertEqual(analyze.design_comparison(current, (simultaneous, order, ready))['contrast'],
                         'same_workload')
        descriptive = analyze.design_comparison(current, (simultaneous, order, ready), descriptive=True)
        self.assertTrue(descriptive['design_matched'])
        self.assertEqual(descriptive['contrast'], 'descriptive')
        c2['original'] = dict(qualification=dict(qualified, eligible_for_native_stream_comparison=False))
        c2['auxiliary_native'] = dict(eligible_for_supplemental_observation=True)
        supplemental = analyze.design_comparison(current, (c1, order, ready))
        self.assertTrue(supplemental['supplemental_native_paired_evidence'])
        self.assertFalse(supplemental['original_paired_eligibility']['native'])
        c1['recorded_source_bindings'] = dict.fromkeys(analyze.COMMON_LEASE_SOURCES, 'changed-runtime')
        mm = analyze.design_comparison(current, (c1, order, ready))
        self.assertEqual(mm['contrast'], 'descriptive')
        self.assertFalse(mm['original_paired_eligibility']['monitored'])

    def test_both_discrete_orders_attain_the_verified_shared_resource_lower_bound(self):
        graph = dict(west=[R], south=[R], intersection=['east', 'north'], east=[], north=[])
        tasks = {'4': ['west', 'east'], '5': ['south', 'north']}
        base = dict(graph=graph, tasks=tasks, reason='solved', limits=dict(horizon=8))
        first = ['west', R, 'east']
        other = ['south', R, 'north']
        for a, b, expected in ((first, ['south', *other], ['4', '5']),
                               (['west', *first], other, ['5', '4'])):
            plan = dict(base, algorithm='fixture', paths={'4': a, '5': b})
            evidence = analyze.discrete_plan_evidence(plan, [R])
            self.assertTrue(evidence['optimum_verified'])
            self.assertEqual(evidence['recomputed_cost'], 5)
            self.assertEqual(evidence['cost_lower_bound'], 5)
            self.assertEqual([r['goal_id'] for r in evidence['discrete_resource_order'][R]], expected)
        unsafe = dict(base, algorithm='fixture', paths={'4': first, '5': other})
        self.assertFalse(analyze.discrete_plan_evidence(unsafe, [R])['valid_and_conflict_free'])

    def test_s01_order_wait_and_accepted_uuid(self):
        left = task('tb1', '4', 2, 'front', 55, 57.75)
        right = task('tb2', '5', 2, 'rear', 60, 65)
        rows = [
            event('grant', 55),
            event('wait', 55, 'tb2', '5', holder='tb1', reason='resource_held'),
            event('bind', 55.02, token=2, uuid='front', a0_registered=True),
            event('wait_end', 58.5, 'tb2', '5', holder='tb1'),
            event('grant', 60, 'tb2', '5', 'L2'),
            event('bind', 60.02, 'tb2', '5', 'L2', token=2, uuid='rear', a0_registered=True),
        ]
        physical = {R: {'tb1': ([57.5, 57.75, 58., 58.25, 58.5, 59.75, 60., 60.25],
                               [-1, -1, 1, 1, 1, 1, 1, 1])}}
        order = workorder([['4'], ['5']])
        rows = native_journal(with_release(rows, order, left, left, 57.5, [58., 58.25, 58.5]), left, right)
        result = analyze.audit_leases(order, [left, right], rows, physical, WINDOW, .30, [])
        first = result['leases'][0]
        self.assertEqual(first['verdict'], 'confirmed_clear_before_release')
        self.assertTrue(first['bound_goals'][0]['footprint_occupied_at_terminal'])
        self.assertTrue(first['bound_goals'][0]['lease_held_at_terminal'])
        self.assertTrue(first['runtime_release_samples']['matching_fresh_clear_samples'])
        self.assertEqual(first['footprint']['confirmed_clear_g'], 58.25)
        wait, = result['predispatch_waits']
        self.assertEqual(wait['duration_sim_s'], 3.5)
        self.assertEqual(wait['end_source'], 'wait_end')
        self.assertTrue(wait['known_holder'])
        self.assertIsNone(wait['active_waiter_uuid'])
        self.assertEqual(wait['eventual_request_uuid'], 'rear')
        self.assertEqual(wait['actual_request_g'], 60)
        self.assertFalse(result['handoffs'][0]['previous_owner_occupied_at_grant'])
        self.assertIsNone(result['deadlock_count'])

    def test_narrow_chain_preserves_two_distinct_uuids_and_retains_after_first_success(self):
        first = task('tb1', '4', 2, 'initial', 55, 57.75)
        second = task('tb1', '6', 3, 'clearing', 60, 61.45)
        rows = [event('grant', 55),
                event('bind', 55.02, token=2, uuid='initial', a0_registered=True),
                event('retained', 57.75, token=2, uuid='initial'),
                event('continue', 60, goal='6'),
                event('bind', 60.02, goal='6', token=3, uuid='clearing', a0_registered=True)]
        physical = {R: {'tb1': ([57.5, 57.75, 58., 60.85, 61.0, 61.2, 61.4, 61.5],
                               [-1, -1, -1, -1, 1, 1, 1, 1])}}
        order = workorder([['4', '6']])
        rows = native_journal(with_release(rows, order, first, second, 57.5, [61.5, 61.6, 61.7]),
                              first, second)
        physical[R]['tb1'][0].extend([61.6, 61.7])
        physical[R]['tb1'][1].extend([1, 1])
        audit = analyze.audit_leases(order, [first, second], rows, physical, WINDOW, .30, [])
        lease, = audit['leases']
        self.assertEqual(lease['goal_chain'], ['4', '6'])
        self.assertTrue(lease['bound_goals'][0]['footprint_occupied_at_terminal'])
        self.assertFalse(lease['bound_goals'][1]['footprint_occupied_at_terminal'])
        self.assertTrue(lease['final_terminal_uuid_matched'])
        self.assertEqual(lease['verdict'], 'confirmed_clear_before_release')
        self.assertEqual(audit['journal_errors'], [])

    def test_canceled_owner_occupied_with_lease_retained_until_original_stop(self):
        owner = task('tb1', '4', 2, 'canceled-in-resource', 55, 79.16)
        owner.update(observed_terminal='canceled', outcome='canceled')
        rows = [event('grant', 55),
                event('bind', 55.02, token=2, uuid=owner['uuid'], a0_registered=True),
                event('wait', 65, 'tb2', '5', holder='tb1', reason='resource_held'),
                event('wait_end', 140, 'tb2', '5', holder='tb1', reason='allocator_halted'),
                event('retained', 140, token=2, uuid=owner['uuid'], reason='stop_with_unreleased_lease'),
                event('closed', 140, retained_leases=['L1'])]
        physical = {R: {'tb1': ([79., 79.2, 140.], [-1, -1, -1])}}
        audit = analyze.audit_leases(workorder([['4'], ['5']]), [owner], native_journal(rows, owner),
                                     physical, WINDOW, .30, [])
        lease, = audit['leases']
        self.assertTrue(lease['bound_goals'][0]['footprint_occupied_at_terminal'])
        self.assertEqual(lease['verdict'], 'retained_to_stop_after_failure_while_occupied')
        self.assertIsNone(audit['predispatch_waits'][0]['eventual_request_uuid'])

    def test_recovery_extends_a_live_lease_with_distinct_goal_and_verified_clearance(self):
        order = workorder([['4'], ['5']])
        order['goals'].append(dict(goal_id='6', robot='tb1', x=1.12, y=.06, release_g=85))
        order['resource_recovery'] = dict(version='exp03-resource-recovery-v1', resource=R,
                                         after_goal_id='4', goal_id='6', deadline_g=105)
        original = task('tb1', '4', 2, 'native-canceled', 55, 79.16)
        original.update(observed_terminal='canceled', outcome='canceled')
        recovery = task('tb1', '6', 3, 'clearance', 85, 91.7)
        rear = task('tb2', '5', 2, 'rear', 95, 101)
        rows = [event('grant', 55),
                event('bind', 55.02, token=2, uuid=original['uuid'], a0_registered=True),
                dict(event('attempted', 85, goal='6'), kind=analyze.RECOVERY_PREFIX + 'attempted',
                     original_goal_id='4', original_token=2, original_uuid=original['uuid'],
                     original_raw_status=5, original_terminal_g=79.16, original_A0_terminal_ack=True,
                     sample=dict(occupied_by=['tb1'], footprint_gap_m=-.2, odom_g=84.95, generated_g=84.99)),
                event('continue', 85, goal='6', token=3),
                event('bind', 85.02, goal='6', token=3, uuid=recovery['uuid'], a0_registered=True),
                event('grant', 95, 'tb2', '5', 'L2'),
                event('bind', 95.02, 'tb2', '5', 'L2', token=2, uuid=rear['uuid'], a0_registered=True)]
        for g in (original, recovery):
            rows.append(dict(kind='a0_safety_ack', sim=g['terminal_g'], robot='tb1', request_uuid=g['uuid'],
                             token=g['token'], original_kind='rl_actual_nav2_goal_result', not_dispatched=False,
                             safety_ack=dict(session_id=8, robot=1, token=g['token'], uuid=g['uuid'],
                                             kind='result', ok=True, event_observed=True)))
        rows = native_journal(with_release(rows, order, original, recovery, 58, [92.0, 92.2, 92.4]),
                              original, recovery, rear)
        physical = {R: {'tb1': ([58., 79., 79.2, 84.9, 85., 91.5, 91.7, 91.9, 92.1, 92.3, 92.4, 95.],
                               [-1, -1, -1, -1, -1, -1, 1, 1, 1, 1, 1, 1])}}
        def audit(log):
            return analyze.audit_leases(order, [original, recovery, rear], log, physical,
                                        WINDOW, .30, [], 8)['leases'][0]
        lease = audit(rows)
        self.assertEqual(lease['registered_goal_chain'], ['4'])
        self.assertEqual(lease['goal_chain'], ['4', '6'])
        witness = lease['recovery']
        self.assertEqual(witness['original_failure_status'], 'canceled')
        self.assertEqual(witness['distinct_accepted_clearance_uuid'], 'clearance')
        self.assertTrue(witness['next_grant_after_independent_clear_verified'])
        without_ack = [r for r in rows if not (r['kind'] == 'a0_safety_ack' and
                       r.get('original_kind') == 'rl_actual_nav2_goal_result' and r['token'] == 2)]
        self.assertFalse(audit(without_ack)['recovery']['physical_release_verified'])

    def test_fixture_cancellation_requires_original_action_and_terminal_uuid(self):
        request = event('fixture', 70, token=2, uuid='original-uuid',
                        intentional_fixture_perturbation=True, condition='exp03_fixture_cancel_requested',
                        original_A0_admitted=True, original_handle_status=2, original_accepted_g=55,
                        sample=dict(odom_g=69.95, generated_g=69.99, occupied_by=['tb1'], footprint_gap_m=-.08))
        bound = dict(binding=request, accepted=True, accepted_g=55,
                     native=dict(a0_response_ack_g=55, raw_terminal_g=70.01,
                                 raw_status=5, a0_terminal_ack_g=70.01))
        terminal = event('fixture-terminal', 70.01, token=2, uuid='original-uuid',
                         intentional_fixture_perturbation=True, terminal='canceled', raw_status=5,
                         a0_terminal_ack=True)
        hold = dict(uuid='original-uuid', hold_end_g=69, hold_end_kind='exp02_motion_hold_released',
                    independently_verified=True)
        spec = dict(resource=R, goal_id='4', trigger_g=70, deadline_g=71)
        series = ([69.9, 70], [-.06, -.04])
        def verify():
            return analyze.fixture_cancellation(spec, request, [terminal], [bound], [hold],
                                                series, .3, dict(max_pose_age_sim_s=.25))
        self.assertTrue(verify()['verified'])
        terminal['uuid'] = 'another-goal'
        self.assertFalse(verify()['verified'])

    def test_hold_release_while_occupied_remains_distinct_from_lease_release(self):
        goal = task('tb1', '4', 2, 'front', 55, 60.3)
        rows = [event('grant', 55), event('bind', 55.02, token=2, uuid='front', a0_registered=True)]
        physical = {R: {'tb1': ([59., 59.2, 59.4, 59.6, 59.8, 60., 60.2, 60.4, 60.6],
                               [-1, -1, -1, -1, -1, .2, .2, .2, .2])}}
        holds = [dict(end=dict(kind='exp02_motion_hold_released', uuid='front',
                              hold_id='delay', sim_ns=59_300_000_000), verified=True)]
        order = workorder([['4']])
        rows = native_journal(with_release(rows, order, goal, goal, 59, [60.33, 60.40, 60.50]), goal)
        lease, = analyze.audit_leases(order, [goal], rows, physical, WINDOW, .30, holds)['leases']
        self.assertEqual(lease['verdict'], 'confirmed_clear_before_release')
        self.assertTrue(lease['motion_holds'][0]['footprint_occupied_at_hold_end'])
        self.assertTrue(lease['motion_holds'][0]['lease_held_at_hold_end'])

    def test_runtime_release_requires_consecutive_clear_peer_sequences(self):
        goal = task('tb1', '4', 2, 'front', 55, 57.75)
        order = workorder([['4']])
        rows = with_release([event('grant', 55), event('bind', 55.02, token=2, uuid='front',
                                                       a0_registered=True)],
                            order, goal, goal, 57.5, [58., 58.25, 58.5])
        rows[-1]['clear_samples'][1]['peer_sequence'] = 20
        physical = {R: {'tb1': ([57.5, 57.75, 58., 58.25, 58.5], [-1, -1, 1, 1, 1])}}
        lease, = analyze.audit_leases(order, [goal], native_journal(rows, goal),
                                      physical, WINDOW, .30, [])['leases']
        self.assertTrue(lease['footprint']['confirmed_clear_by_release'])
        self.assertFalse(lease['runtime_release_samples']['matching_fresh_clear_samples'])
        self.assertEqual(lease['verdict'], 'release_unverified')

    def test_premature_release_missing_pose_and_mismatched_uuid(self):
        goal = task('tb1', '4', 2, 'actual', 55, 57.5)
        rows = [event('grant', 55), event('bind', 55.02, token=2, uuid='wrong'),
                event('release', 58, token=2, uuid='wrong')]
        physical = {R: {'tb1': ([57.75, 58.25], [-1, -1])}}
        audit = analyze.audit_leases(workorder([['4']]), [goal], rows, physical, WINDOW, .50, [])
        self.assertEqual(audit['leases'][0]['verdict'], 'release_while_physically_occupied')
        self.assertEqual(audit['journal_errors'][0]['reason'], 'bind_does_not_match_native_request')
        audit = analyze.audit_leases(workorder([['4']]), [goal], rows, {}, WINDOW, .30, [])
        self.assertEqual(audit['leases'][0]['verdict'], 'release_unverified')
        self.assertIsNone(audit['leases'][0]['footprint']['occupied_at_release'])

    def test_unobserved_reentry_cannot_be_ruled_out_after_gap(self):
        series = ([55, 55.2, 55.4, 56.0], [-1, 1, 1, 1])
        physical = analyze.clearance_evidence(series, 55, 56, 140, .30)
        self.assertFalse(physical['confirmed_clear_by_release'])
        self.assertEqual(physical['confirmed_clear_g'], 55.4)

    def test_footprint_can_touch_resource_before_model_center_enters(self):
        poses = {'tb1': {55: (.34, .34, 0)}}
        model_box = [[-.08, -.06], [.08, -.06], [.08, .06], [-.08, .06]]
        series = analyze.footprint_series(workorder([['4']])['resources'], poses, model_box)
        self.assertTrue(analyze.sampled_state(series[R]['tb1'], 55, .30))

    def test_history_distinguishes_success_inside_and_clearance_before_censored_terminal(self):
        front = task('tb1', '4', 2, 'front', 55, 72)
        exit_goal = task('tb1', '6', 3, 'exit', 73, 140)
        exit_goal['outcome'] = 'canceled'
        summary = dict(window_g=WINDOW, task_goals=[front, exit_goal],
                       robot_motion={'tb1': dict(model_coverage=dict(
                           first_g=20, last_g=139.9, missing_intervals_g=[]))},
                       resource_evidence={R: dict(nominal_participants=['tb1'], base_in_region={
                           'tb1': dict(intervals_g=[[70, 75]], isolated_samples_g=[])})})
        success, canceled = analyze.historical_goal_occupancy(summary)
        self.assertTrue(success['estimated_occupied_at_terminal'])
        self.assertIsNone(success['last_estimated_clear_g'])
        self.assertIsNone(canceled['estimated_occupied_at_terminal'])
        self.assertEqual(canceled['last_estimated_clear_g'], 75)

    def test_original_closure_required_and_auxiliary_pass_stays_separate(self):
        with TemporaryDirectory() as tmp:
            batch = Path(tmp)
            run = batch / 'r1'
            journal = batch / 'execution.jsonl'
            journal.write_text(json.dumps(dict(slot='r1', state='HOST_EXITED')) + '\n')
            with self.assertRaisesRegex(ValueError, 'no original runner closure'):
                analyze.original_closure(run)
            closure = dict(slot='r1', state='UNQUALIFIED_PRESERVED')
            journal.write_text(json.dumps(closure) + '\n')
            path = batch / 'aux.json'
            row = dict(case=str(run), original=dict(closure=closure), archived_scan=dict(session_id=1),
                       auxiliary=dict(pass_=True, applies_to_original_status=False))
            analyze.write_json(path, dict(schema='exp02-optional-cli-audit-v1', cases=[row]))
            actual = analyze.original_closure(run)
            relevant = analyze.auxiliary_evidence(path, run, dict(network=dict(session_id=1)), actual)
            self.assertTrue(relevant['evidence']['pass_'])
            self.assertEqual(actual['state'], 'UNQUALIFIED_PRESERVED')
            self.assertFalse(relevant['applies_to_original_status'])


if __name__ == '__main__':
    unittest.main()
