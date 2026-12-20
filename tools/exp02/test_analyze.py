"""Focused unit fixtures for offline classification, separate from run evidence."""
import csv
from itertools import combinations
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import analyze
import s06_wait_cycle


class TestDiagnostics(unittest.TestCase):
    def test_stamped_contact_after_clock_barrier(self):
        start = 95 * analyze.NANO
        step = 10_000_000
        before = dict(kind="clock", seq=9500, sim_ns=start, rx_mono_ns=1_000_000_000)
        after = dict(kind="clock", seq=9501, sim_ns=start + step, rx_mono_ns=2_100_000_000)
        contact = dict(kind="contacts", robot="tb1", seq=950, source_sim_ns=start + 4_000_000,
                       rx_mono_ns=1_600_000_000, clock_sim_ns=start, clock_rx_mono_ns=before["rx_mono_ns"],
                       states=[dict(collision1_name="tb1::base_link::base_collision", collision2_name="wall")])

        def read(rows, clock_step=step):
            with patch.object(analyze, "jsonl", return_value=rows):
                streams, _, rejected, _ = analyze.timed_observer(None, .5, contact_clock_step_ns=clock_step)
                return streams["contacts"], rejected

        rows = [before, contact, after]
        self.assertEqual(read(rows, None)[0], [])
        accepted, rejected = read(rows)
        self.assertEqual(accepted, [dict(contact, g=95.004, clock_bracketed=True)])
        self.assertEqual(rejected, [])
        with self.assertRaises(ValueError):
            read(rows, 20_000_000)
        for bad in ([before, contact], [contact, after], [before, contact, dict(after, seq=9502)],
                    [before, contact, dict(after, sim_ns=start + 2*step)],
                    [before, contact, dict(after, rx_mono_ns=2_100_000_001)],
                    [before, dict(contact, rx_mono_ns=after["rx_mono_ns"]), after],
                    [before, dict(contact, clock_rx_mono_ns=before["rx_mono_ns"]-1), after],
                    [before, dict(contact, kind="plan"), after],
                    *([before, dict(contact, source_sim_ns=t), after]
                      for t in (None, 0, start-1, start+step+1))):
            with self.subTest(rows=bad):
                kept, rejected = read(bad)
                self.assertFalse(kept)
                self.assertEqual(rejected[0]["count"], 1)

        # An actual missing receipt stays missing, even after validating 950.
        following = dict(contact, seq=952, clock_sim_ns=start+step, source_sim_ns=start+step,
                         clock_rx_mono_ns=after["rx_mono_ns"], rx_mono_ns=2_110_000_000, states=[])
        kept, _ = read([*rows, following])
        report = analyze.contact_summary(kept, 95., 95.01, ("tb1",), 10, .25, .15, True)
        self.assertEqual(report["topic_coverage"]["tb1"]["sequence_discontinuities"], 1)
        self.assertFalse(report["qualified_negative_for_monitored_stream"])
        self.assertTrue(report["observed_event_counts"])

    def test_oriented_signed_clearance(self):
        a = np.array([[-1., -.5], [1., -.5], [1., .5], [-1., .5]])
        variants = np.array([a + [3, 2], a + [0, 1], a + [0, .8],
                             analyze.transform(a, [2, 0], math.pi / 2)])
        np.testing.assert_allclose(analyze.signed_clearance(a, variants),
                                   [math.sqrt(2), 0, -.2, .5], atol=1e-8)

    def test_gaps_and_interpolated_durations(self):
        ts = np.array([0., .1, .2, 1., 1.1])
        ys = np.array([.2, 0., .2, 0., 0.])
        events = analyze.under_threshold(ts, ys, .1, .3)
        np.testing.assert_allclose(events["intervals_g"], [[.05, .15], [1., 1.1]])
        self.assertAlmostEqual(events["duration_sim_s"], .2)
        self.assertEqual(analyze.span(ts, 0., 1.1, .3)["missing_intervals_g"], [(.2, 1.)])

    def test_plan_geometry_includes_collinear_and_crossing(self):
        line = [[0., 0.], [2., 0.]]
        self.assertEqual(analyze.first_intersection(np.array(line),
                                                    np.array([[1., -1.], [1., 1.]])), [1., 0.])
        self.assertEqual(analyze.first_intersection(np.array(line),
                                                    np.array([[1., 0.], [3., 0.]])), [1., 0.])
        self.assertIsNone(analyze.first_intersection(np.array(line),
                                                     np.array([[1., 1.], [3., 1.]])))

    def test_dual_bumper_notifications_make_one_part_pair_episode(self):
        a, b = "tb1::base_link::base_collision", "tb2::base_link::base_collision"
        rows = [dict(robot="tb1", g=1.0, seq=1, states=[dict(collision1_name=a, collision2_name=b)]),
                dict(robot="tb2", g=1.1, seq=1, states=[dict(collision1_name=b, collision2_name=a)])]
        summary = analyze.contact_summary(rows, 0., 2., ("tb1", "tb2"), 10, .25, .15, True)
        self.assertEqual(summary["observed_event_counts"], {"robot_robot": 1})
        self.assertFalse(summary["qualified_negative_for_monitored_stream"])
        self.assertEqual(summary["events"][0]["reporters"], ["tb1", "tb2"])

    def test_native_witness_and_categories(self):
        state = lambda a, b: dict(collision1=a, collision2=b)
        controls = dict(kind="native_end", first_sim_ns=0, last_sim_ns=2_000_000_000,
                        max_sim_gap_ns=1_000_000, nonincreasing_sim_packets=0, serialization_errors=0,
                        packets=2001)
        data = dict(kind="native_contacts", stream="gazebo_physics_contacts",
                    source_sim_ns=1_000_000_000,
                    gazebo={"contact": [
                        state("tb1::link::wheel_left", "my_floor::wall_3::collision"),
                        state("tb2::link::base_collision", "tb3::link::base_collision"),
                        state("tb3::link::wheel_right", "ground_plane::link::ground"),
                    ]})
        calibrated = dict(chassis_and_separation_validated=True, wheel_only_miss_validated=True)
        with TemporaryDirectory() as temp:
            native = Path(temp) / "native.jsonl"
            native.write_text("\n".join(map(json.dumps, [dict(kind="native_ready"), data, controls])))
            summary = analyze.native_contact_summary(native, .2, 1.8,
                                                      ("tb1", "tb2", "tb3"), calibrated, .005, .01)
        self.assertEqual(summary["observed_event_counts"],
                         {"robot_environment": 1, "robot_robot": 1, "ground": 1})
        self.assertEqual(summary["observed_non_ground_episodes"], 2)
        self.assertTrue(summary["eligible_for_native_stream_comparison"])
        self.assertNotIn("stamp_trace", summary)

    def test_native_v3_window_uses_source_ticks_and_retains_order_diagnostics(self):
        start = 20 * analyze.NANO
        stamps = [0, start, start + 2_000_000, start + 1_000_000, start + 1_000_000,
                  start + 3_000_000, start + 4_000_000]
        controls = [
            dict(kind="native_waiting", world="test_world", stamp_trace_format="sim_ns_lines_v1",
                 stamp_trace_file="native.jsonl.stamps"),
            dict(kind="native_topic_advertised", topic="/gazebo/test_world/physics/contacts",
                 arrival_monotonic_ns=10),
            dict(kind="native_ready", arrival_monotonic_ns=20),
            dict(kind="native_end", first_sim_ns=stamps[0], last_sim_ns=stamps[-1],
                 max_sim_gap_ns=start, nonincreasing_sim_packets=2, serialization_errors=0,
                 packets=len(stamps), stamp_trace_lines=len(stamps), stamp_trace_complete=True)
        ]
        calibrated = dict(chassis_and_separation_validated=True, wheel_only_miss_validated=True)
        with TemporaryDirectory() as temp:
            native = Path(temp) / "native.jsonl"
            native.write_text("\n".join(map(json.dumps, controls)))
            sidecar = native.with_name(native.name + ".stamps")
            sidecar.write_text("".join(f"{stamp}\n" for stamp in stamps))
            args = (native, 20., 20.004, ("tb1", "tb2", "tb3"), calibrated, .005, .002)
            summary = analyze.native_contact_summary(*args)
            gapped = analyze.native_contact_summary(*args[:-1], .0005)
            with sidecar.open("a") as stream:
                stream.write("123")
            truncated = analyze.native_contact_summary(*args)
            sidecar.write_text("".join(f"{stamp}\n" for stamp in stamps[:-1]))
            short = analyze.native_contact_summary(*args)
            sidecar.unlink()
            missing = analyze.native_contact_summary(*args)
        self.assertTrue(summary["eligible_for_native_stream_comparison"])
        self.assertEqual(summary["startup_topic"]["topic"], "/gazebo/test_world/physics/contacts")
        self.assertEqual(summary["startup_topic"]["first_packet_mono_ns"], 20)
        coverage = summary["stamp_trace"]["coverage"]
        self.assertEqual(coverage["max_window_gap_ns"], 1_000_000)
        self.assertEqual(coverage["unique_source_ticks"], 5)
        self.assertEqual(coverage["duplicate_source_packets"], 1)
        self.assertEqual(coverage["adjacent_source_regressions"], 1)
        self.assertFalse(gapped["whole_stream_window_coverage"])
        self.assertTrue(gapped["stamp_trace"]["complete"])
        self.assertEqual(truncated["stamp_trace"]["error"], "invalid_stamp_line")
        self.assertEqual(short["stamp_trace"]["error"], "stamp_packet_count_mismatch")
        self.assertEqual(missing["stamp_trace"]["error"], "missing_stamp_trace")
        self.assertFalse(truncated["whole_stream_window_coverage"])
        self.assertFalse(missing["whole_stream_window_coverage"])

    def test_distinguish_rejected_and_real_abort(self):
        goals = [dict(robot="tb1", x=0, y=0, release_g=25),
                 dict(robot="tb2", x=1, y=0, release_g=25)]
        runtime = [
            dict(kind="exp02_fixed_goal_attempt", goal_id="1", robot="tb1", sim=25., token=None,
                 allocator_rejection="candidate_masked_or_invalid"),
            dict(kind="exp02_fixed_goal_attempt", goal_id="2", robot="tb2", sim=25., token=1),
            dict(kind="rl_actual_nav2_goal_request", robot="tb2", sim=25., token=1, request_uuid="abc"),
            dict(kind="rl_actual_nav2_goal_response", robot="tb2", sim=25., token=1,
                 request_uuid="abc", accepted=True),
            dict(kind="rl_actual_nav2_goal_result", robot="tb2", sim=31., token=1,
                 request_uuid="abc", raw_status=6),
        ]
        streams = {"status": [], "feedback": []}
        outcomes = analyze.task_outcomes({"goals": goals}, runtime, streams, {}, 20., 140., True)
        self.assertEqual([g["outcome"] for g in outcomes], ["allocator_rejected", "aborted"])
        self.assertIsNone(outcomes[0]["observed_terminal"])
        self.assertEqual(outcomes[1]["terminal_g"], 31.)
        failure = analyze.task_outcomes({"goals": goals}, [], streams, {}, 20., 140., False)
        self.assertTrue(all(g["outcome"] == "start_failure" for g in failure))

    def test_region_endpoint_keeps_nominal_target_and_matches_dispatched_world_target(self):
        order = {"goals": [dict(robot="tb1", x=1., y=2., release_g=25),
                           dict(robot="tb2", x=0., y=0., release_g=25)]}
        rows = [
            dict(kind="exp02_region_endpoint_resolution", robot="tb1", goal_id="1",
                 sim=25., token=1, decision_id=1, resolution="region_cell_selected",
                 selected_target=[1.08, 2.], actual_target=[1.08, 2.],
                 selection_displacement_m=.08, max_displacement_m=.10),
            dict(kind="exp02_fixed_goal_attempt", robot="tb1", goal_id="1",
                 sim=25., token=1, decision_id=1),
            dict(kind="rl_actual_nav2_goal_request", robot="tb1", token=1, request_uuid="one",
                 sim=25., merge_map_target=[1.08, 2.], actual_goal_frame="map",
                 actual_goal_position=[.08, 0., 0.]),
            dict(kind="rl_actual_nav2_goal_response", robot="tb1", token=1,
                 request_uuid="one", sim=25., accepted=True),
            dict(kind="exp02_region_endpoint_resolution", robot="tb2", goal_id="2",
                 sim=25., token=None, decision_id=1, resolution="no_legal_region_cell",
                 selected_target=[0., 0.], actual_target=None,
                 selection_displacement_m=0., max_displacement_m=.10),
            dict(kind="exp02_fixed_goal_attempt", robot="tb2", goal_id="2",
                 sim=25., token=None, decision_id=1, allocator_rejection="candidate_masked_or_invalid")
        ]
        streams = {
            "status": [], "feedback": [], "local_plan": [],
            "plan": [
                dict(g=26., robot="tb1", frame_id="merge_map", points=[[0., 2.], [1., 2.]]),
                dict(g=26.1, robot="tb1", frame_id="merge_map", points=[[0., 2.], [1.08, 2.]]),
                dict(g=26.2, robot="tb1", frame_id="map", points=[[-1., 0.], [.08, 0.]])
            ]
        }
        goals = analyze.task_outcomes(order, rows, streams, {}, 20., 140., True)
        self.assertEqual(goals[0]["target"], [1., 2.])
        self.assertEqual(goals[0]["requested_merge_map_target"], [1.08, 2.])
        self.assertAlmostEqual(goals[0]["requested_displacement_from_nominal_m"], .08)
        self.assertEqual(goals[0]["region_endpoint_resolution"]["reason"], "region_cell_selected")
        self.assertEqual(goals[1]["outcome"], "allocator_rejected")
        self.assertIsNone(goals[1]["requested_merge_map_target"])
        self.assertIsNone(goals[1]["region_endpoint_resolution"]["reserved_target"])
        routes, plans = analyze.route_evidence(streams, rows, goals, {("tb1", "map"): ([1., 2.], 0.)},
                                               20., 140., 2., .02)
        self.assertEqual(routes["counts"]["no_unambiguous_goal"], 1)
        self.assertEqual(len(plans["tb1"]), 2)
        for _, points, _ in plans["tb1"]:
            np.testing.assert_allclose(points[-1], [1.08, 2.])

    def test_wait_for_cycle_requires_persistence_and_observable_no_motion(self):
        robots = ("tb1", "tb2", "tb3")
        goals = [dict(robot=r, uuid=r, accepted_g=1., terminal_g=None) for r in robots]
        model = {r: {float(g): (0., 0., 0.) for g in range(1, 9)} for r in robots}
        cycle = [dict(kind="wait_edge", waiter=waiter, holder=holder,
                      start_g=1. + i, end_g=8., waiter_uuid=waiter,
                      resource="door", evidence="controller interval witness")
                 for i, (waiter, holder) in enumerate(zip(robots, (*robots[1:], robots[0])))]
        answers = [analyze.wait_trace_evidence(rows, goals, model, 0., 9., 4., .05, 1.1)
                   for rows in ([], cycle[:1], cycle)]
        self.assertEqual([a["deadlock_count"] for a in answers], [None, 0, 1])
        interval, = answers[-1]["cycle_intervals"]
        self.assertEqual((interval["start_g"], interval["end_g"]), (3., 8.))
        model["tb2"][6.] = (1., 0., 0.)
        moving = analyze.wait_trace_evidence(cycle, goals, model, 0., 9., 4., .05, 1.1)
        self.assertEqual(moving["deadlock_count"], 0)
        del model["tb3"][4.]
        missing = analyze.wait_trace_evidence(cycle, goals, model, 0., 9., 4., .05, 1.1)
        self.assertIsNone(missing["deadlock_count"])

    def test_exploration_uses_original_requests_and_hq_activation_evidence(self):
        first = dict(kind="rl_actual_nav2_goal_request", robot="tb1", sim=25.,
                     token=1, request_uuid="one")
        rows = [
            first, dict(first),
            dict(kind="goal_accepted", robot="tb1", token=1, uuid="one", sim=25.1),
            dict(kind="goal_terminal", robot="tb1", token=1, uuid="one",
                 status="succeeded", sim=30.),
            dict(kind="rl_actual_nav2_goal_request", robot="tb2", sim=25.,
                 token=1, request_uuid="two"),
            dict(kind="rl_actual_nav2_goal_result", robot="tb2", sim=36.,
                 token=1, request_uuid="two", raw_status=5),
            dict(kind="goal_terminal", robot="tb2", token=1, uuid="two", status="aborted", sim=36.),
            dict(kind="goal_terminal", robot="tb3", token=1, uuid="orphan",
                 status="succeeded", sim=32.),
            dict(kind="shared_navigation_activation_requested", sim=40., activation_sim_ns=40_000_000_000,
                 first_successes={"tb1": {"sim": 30., "uuid": "one", "token": 1}}),
            dict(kind="shared_navigation_map_activated", sim=40.2, activation_sim_ns=40_000_000_000),
            dict(kind="rl_real_inference", sim=35., decision_id=3, observed_state_and_candidates=dict(
                valid_counts=[0, 0, 1], robots=[dict(id="tb1", state="idle"),
                                               dict(id="tb2", state="active"),
                                               dict(id="tb3", state="idle")])),
        ]
        goals = analyze.task_outcomes({"mode": "exploration", "goals": []}, rows,
                                      {"status": [], "feedback": []}, {}, 20., 140., True)
        self.assertEqual([g["outcome"] for g in goals], ["succeeded", "canceled"])
        self.assertTrue(all(g["release_g"] is None for g in goals))
        self.assertEqual(goals[0]["terminal_source"], "original_hq_goal_terminal")
        evidence = analyze.exploration_evidence(
            rows, goals, [dict(robot="tb1", g=35., condition="no_candidate_wait", valid_count=0)],
            ("tb1", "tb2", "tb3"), 20., 140., True)
        self.assertEqual(evidence["robots"]["tb2"]["hq_terminal_counts"], {"aborted": 1})
        self.assertEqual(evidence["robots"]["tb3"]["observed_request_count"], 0)
        self.assertEqual(evidence["robots"]["tb1"]["wait_zero_candidate_count"], 1)
        self.assertEqual(evidence["robots"]["tb1"]["idle_zero_candidate_snapshots"],
                         [{"g": 35., "decision_id": 3}])
        self.assertEqual(evidence["robots"]["tb2"]["idle_candidate_snapshot_count"], 0)
        self.assertEqual(evidence["robots"]["tb1"]["first_hq_goal_success"]["g"], 30.)
        self.assertEqual(evidence["shared_navigation"]["activation_epoch_g"], 40.)
        self.assertEqual(evidence["shared_navigation"]["activated_logged_g"], 40.2)
        self.assertEqual(evidence["unmatched_hq_terminals"][0]["uuid"], "orphan")

    def test_s06_induced_cycle_requires_live_holds_driver_and_occupied_resources(self):
        fixture = s06_wait_cycle
        base = dict(category="dispersal-hall", id="exp02-S04-dispersed", source_provenance={})
        walls = [(-3.1, -2.6, -2.9, 2.6), (2.9, -2.6, 3.1, 2.6),
                 (-3.1, -2.6, 3.1, -2.4), (-3.1, 2.4, 3.1, 2.6)]
        scene, order = fixture.fixture(base, walls, "cycle")
        self.assertEqual(scene["source_provenance"]["source_scene_id"], "exp02-S04-dispersed")
        holds = order["motion_holds"]["holds"]
        self.assertEqual([h["release_g"] for h in holds], [44., 44., 41.5])
        robots = fixture.ROBOTS
        acceptance = [dict(kind="rl_actual_nav2_goal_response", robot=r, request_uuid=r,
                           accepted_uuid=r, accepted=True, sim=35.01) for r in robots]
        goals = [dict(robot=h["robot"], goal_id=h["goal_id"], uuid=h["robot"], token=1,
                      requested_merge_map_target=fixture.TARGETS[h["robot"]], accepted_g=35.01,
                      terminal_g=50., outcome="succeeded") for h in holds]
        times = [i / 10. for i in range(355, 481)]
        model = {r: {g: (*fixture.STARTS[r], 0.) for g in times} for r in robots}
        model["tb3"].update({g: (0., -.30, 0.) for g in times if g >= 47.})
        shared = {(a, b): {g: (model[a][g], model[b][g]) for g in times}
                  for a, b in combinations(robots, 2)}
        corners = np.array([[-.1965, -.1325], [.0685, -.1325], [.0685, .1325], [-.1965, .1325]])
        zero = [0.] * 6
        public = [dict(robot=r, g=g, linear=zero[:3], angular=zero[3:]) for r in robots for g in times]
        with TemporaryDirectory() as name:
            run = Path(name)
            records = []
            for h in holds:
                identity = dict(hold_id=h["id"], goal_id=h["goal_id"], robot=h["robot"],
                                resource=h["resource"], token=1, uuid=h["robot"])
                records.append(dict(identity, kind="exp02_motion_hold_started", sim_ns=35_500_000_000))
                records.append(dict(identity, kind="exp02_motion_command", sim_ns=35_600_000_000,
                                    state="holding", requested=[.2, *zero[1:]], applied=zero,
                                    safety_permitted=True))
                records.append(dict(identity, kind="exp02_motion_hold_released",
                                    sim_ns=round(h["release_g"] * analyze.NANO)))
            records.append(dict(kind="exp02_motion_relay_end", sim_ns=140_000_000_000))
            (run / "motion-hold.jsonl").write_text("\n".join(map(json.dumps, records)))
            with (run / "drive_diagnostics.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["robot", "driver_sim", "target_x", "target_rot", "rx_sim",
                                 "consumed_seq", "state_sync"])
                writer.writerows((r, g, 0., 0., g, i, 1.) for r in robots for i, g in enumerate(times))

            def evaluate(order, accepted):
                return analyze.s06_induced_wait_evidence(
                    order, run, accepted, goals, model, shared, public, corners, 20., 140.)

            result = evaluate(order, acceptance)
            _, single = fixture.fixture(base, walls, "single")
            control = evaluate(single, acceptance)
            masked = evaluate(order, acceptance[:2])
            incomplete = analyze.s06_induced_wait_evidence(
                order, run, acceptance, goals, model, shared, public[1:3], corners, 20., 140.)

        self.assertEqual(result["observed_test_induced_cycle_count"], 1)
        self.assertEqual(result["administrative_hold_break_g"], 41.5)
        self.assertEqual(result["per_hold"]["s06-tb3-hold"]["first_observed_body_exit_g"], 47.)
        self.assertTrue(result["all_injected_holds_verified"])
        self.assertEqual(control["observed_test_induced_cycle_count"], 0)
        self.assertEqual(len(control["edges"]), 1)
        self.assertIsNone(masked["observed_test_induced_cycle_count"])
        self.assertIn("no_original_accepted_request", masked["per_hold"]["s06-tb3-hold"]["issues"])
        self.assertIsNone(incomplete["observed_test_induced_cycle_count"])


if __name__ == "__main__":
    unittest.main()
