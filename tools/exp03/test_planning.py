"""Small graph cases with independently checkable schedules."""

from itertools import combinations, pairwise
import unittest

from tools.exp03.planning import cooperative_astar


class CooperativeAStarTests(unittest.TestCase):
    def assert_schedule(self, graph, tasks, result, horizon):
        self.assertEqual(result.reason, "solved")
        self.assertIsNone(result.failed_agent)
        self.assertEqual(set(result.paths), set(tasks))
        for agent, path in result.paths.items():
            self.assertEqual((path[0], path[-1]), tasks[agent])
            self.assertLessEqual(len(path) - 1, horizon)
            for source, target in pairwise(path):
                self.assertTrue(source == target or target in graph[source])

        def position(path, step):
            return path[min(step, len(path) - 1)]

        for first, second in combinations(result.paths.values(), 2):
            for step in range(max(len(first), len(second)) + 1):
                self.assertNotEqual(position(first, step), position(second, step))
                if step:
                    self.assertNotEqual(
                        (position(first, step - 1), position(first, step)),
                        (position(second, step), position(second, step - 1)),
                    )

    def test_intersection_conflict_requires_wait_and_preserves_priority(self):
        graph = {node: ["intersection"] for node in ("west", "east", "south", "north")}
        graph["intersection"] = ["west", "east", "south", "north"]
        tasks = {"southbound": ("north", "south"), "eastbound": ("west", "east")}
        result = cooperative_astar(graph, tasks, priority=["eastbound", "southbound"], horizon=3)

        self.assert_schedule(graph, tasks, result, 3)
        self.assertEqual(result.paths, {
            "eastbound": ("west", "intersection", "east"),
            "southbound": ("north", "north", "intersection", "south"),
        })
        self.assertEqual(list(result.paths), ["eastbound", "southbound"])

        cutoff = cooperative_astar(graph, tasks, priority=["eastbound", "southbound"], horizon=2)
        self.assertEqual((cutoff.reason, cutoff.failed_agent), ("horizon_exhausted", "southbound"))
        self.assertEqual(cutoff.paths, {"eastbound": result.paths["eastbound"]})

    def test_reverse_edge_requires_detour(self):
        graph = {"a": ["b", "bay"], "b": ["a", "bay"], "bay": ["a", "b"]}
        tasks = {"first": ("a", "b"), "second": ("b", "a")}
        result = cooperative_astar(graph, tasks, priority=["first", "second"], horizon=2)

        self.assert_schedule(graph, tasks, result, 2)
        self.assertEqual(result.paths["second"], ("b", "bay", "a"))

        without_bay = {"a": ["b"], "b": ["a"]}
        failure = cooperative_astar(without_bay, tasks, priority=["first", "second"], horizon=10)
        self.assertEqual((failure.reason, failure.failed_agent), ("no_path", "second"))

    def test_persistent_goal_can_make_the_fixed_order_fail(self):
        graph = {"a": ["b"], "b": ["a", "c", "d"], "c": ["b"], "d": ["b"]}
        tasks = {"park": ("a", "b"), "cross": ("c", "d")}
        failure = cooperative_astar(graph, tasks, priority=["park", "cross"], horizon=8)

        self.assertEqual((failure.reason, failure.failed_agent), ("no_path", "cross"))
        self.assertEqual(failure.paths, {"park": ("a", "b")})

        result = cooperative_astar(graph, tasks, priority=["cross", "park"], horizon=2)
        self.assert_schedule(graph, tasks, result, 2)
        self.assertEqual(result.paths["park"], ("a", "a", "b"))

    def test_goal_arrival_waits_until_after_the_last_prior_visit(self):
        graph = {"a": ["g"], "g": ["a", "b", "bay"], "b": ["g"], "bay": ["g"]}
        tasks = {"cross": ("a", "b"), "park": ("g", "g")}
        result = cooperative_astar(graph, tasks, priority=["cross", "park"], horizon=2)

        self.assert_schedule(graph, tasks, result, 2)
        self.assertEqual(result.paths["park"], ("g", "bay", "g"))

    def test_start_and_goal_reservations_include_step_zero(self):
        graph = {"a": ["b"], "b": ["a"]}
        cases = (
            {"first": ("a", "b"), "second": ("a", "a")},
            {"first": ("b", "b"), "second": ("a", "b")},
        )
        for tasks in cases:
            with self.subTest(tasks=tasks):
                result = cooperative_astar(graph, tasks, priority=["first", "second"], horizon=3)
                self.assertEqual((result.reason, result.failed_agent), ("no_path", "second"))

    def test_horizon_is_inclusive_and_directed_unreachability_is_distinct(self):
        graph = {0: [1], 1: [2], 2: []}
        short = cooperative_astar(graph, {"r": (0, 2)}, priority=["r"], horizon=1)
        self.assertEqual(short.reason, "horizon_exhausted")
        self.assertEqual(short.expansions, 0)

        tasks = {"r": (0, 2)}
        exact = cooperative_astar(graph, tasks, priority=["r"], horizon=2)
        self.assert_schedule(graph, tasks, exact, 2)
        self.assertEqual(exact.paths["r"], (0, 1, 2))

        unreachable = cooperative_astar(graph, {"r": (2, 0)}, priority=["r"], horizon=0)
        self.assertEqual(unreachable.reason, "no_path")

    def test_expansion_budget_is_global_and_deterministic(self):
        graph = {"a": ["b"], "b": [], "c": ["d"], "d": []}
        tasks = {"first": ("a", "b"), "second": ("c", "d")}
        limited = cooperative_astar(graph, tasks, priority=["first", "second"], horizon=2,
                                    max_expansions=1)
        self.assertEqual((limited.reason, limited.failed_agent), ("budget_exhausted", "second"))
        self.assertEqual(limited.expansions, 1)
        self.assertEqual(limited.paths, {"first": ("a", "b")})

        exact = cooperative_astar(graph, tasks, priority=["first", "second"], horizon=2,
                                  max_expansions=2)
        self.assert_schedule(graph, tasks, exact, 2)
        self.assertEqual(exact.expansions, 2)

        stationary = cooperative_astar(graph, {"park": ("a", "a")}, priority=["park"], horizon=0,
                                       max_expansions=0)
        self.assertEqual((stationary.reason, stationary.paths), ("solved", {"park": ("a",)}))

    def test_invalid_model_input_raises(self):
        with self.assertRaisesRegex(ValueError, "priority"):
            cooperative_astar({"a": []}, {"r": ("a", "a")}, priority=[], horizon=0)
        with self.assertRaisesRegex(ValueError, "edge .* unknown vertex"):
            cooperative_astar({"a": ["b"]}, {}, priority=[], horizon=0)
        with self.assertRaisesRegex(ValueError, "task .* unknown vertex"):
            cooperative_astar({"a": []}, {"r": ("a", "b")}, priority=["r"], horizon=0)


if __name__ == "__main__":
    unittest.main()
