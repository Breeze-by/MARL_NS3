"""Tiny exact joint-search comparisons for the discrete CBS baseline."""

from itertools import combinations, pairwise, permutations, product
import unittest

from tools.exp03.cbs import conflict_based_search


def brute_force_cost(graph, tasks, horizon):
    """Enumerate synchronous joint moves with a separate settled flag per agent."""
    starts = tuple(start for start, _ in tasks.values())
    goals = tuple(goal for _, goal in tasks.values())
    if len(set(starts)) != len(starts):
        return None

    pairs = tuple(combinations(range(len(tasks)), 2))
    states = {(starts, (False,) * len(tasks)): 0}
    finished_costs = []
    for step in range(horizon + 1):
        successors = {}
        for (positions, settled), cost in states.items():
            if positions == goals:
                finished_costs.append(cost)
                continue
            if step == horizon:
                continue

            choices = []
            for vertex, goal, parked in zip(positions, goals, settled):
                if parked:
                    choices.append([(vertex, True)])
                    continue
                moves = [(target, False) for target in (vertex, *graph[vertex])]
                if vertex == goal:
                    moves.append((vertex, True))
                choices.append(moves)

            for joint_move in product(*choices):
                targets, parked = zip(*joint_move)
                if len(set(targets)) < len(targets):
                    continue
                if any(targets[i] == positions[j] and targets[j] == positions[i] for i, j in pairs):
                    continue
                state = (targets, parked)
                new_cost = cost + parked.count(False)
                if state not in successors or new_cost < successors[state]:
                    successors[state] = new_cost
        states = successors
    return min(finished_costs, default=None)


class CBSTests(unittest.TestCase):
    def assert_matches_oracle(self, graph, tasks, horizon, result):
        optimal_cost = brute_force_cost(graph, tasks, horizon)
        self.assertEqual(result.horizon, horizon)
        self.assertEqual(result.sum_of_costs, optimal_cost)
        self.assertIsNone(result.budget_level)
        if optimal_cost is None:
            self.assertEqual((result.reason, result.paths), ("infeasible_within_horizon", {}))
            return

        self.assertEqual(result.reason, "optimal_within_horizon")
        self.assertEqual(list(result.paths), list(tasks))
        self.assertEqual(sum(len(path) - 1 for path in result.paths.values()), optimal_cost)
        for agent, path in result.paths.items():
            self.assertEqual((path[0], path[-1]), tasks[agent])
            self.assertLessEqual(len(path) - 1, horizon)
            for source, target in pairwise(path):
                self.assertTrue(source == target or target in graph[source])

        for first, second in combinations(result.paths.values(), 2):
            first = first + (first[-1],) * (horizon + 2 - len(first))
            second = second + (second[-1],) * (horizon + 2 - len(second))
            for a, b in zip(first, second):
                self.assertNotEqual(a, b)
            for (a0, a1), (b0, b1) in zip(pairwise(first), pairwise(second)):
                self.assertNotEqual((a0, a1), (b1, b0))

    def test_intersection_and_deterministic_branch_order(self):
        graph = {"w": ["center"], "s": ["center"], "center": ["e", "n"], "e": [], "n": []}
        tasks = {"east": ("w", "e"), "north": ("s", "n")}
        for horizon, cost in ((2, None), (3, 5)):
            with self.subTest(horizon=horizon):
                result = conflict_based_search(graph, tasks, horizon=horizon)
                self.assert_matches_oracle(graph, tasks, horizon, result)
                self.assertEqual(result.sum_of_costs, cost)

        result = conflict_based_search(graph, tasks, horizon=3)
        self.assertEqual(result.paths, {"east": ("w", "w", "center", "e"),
                                        "north": ("s", "center", "n")})
        reversed_tasks = dict(reversed(list(tasks.items())))
        reversed_result = conflict_based_search(graph, reversed_tasks, horizon=3)
        self.assert_matches_oracle(graph, reversed_tasks, 3, reversed_result)
        self.assertEqual(reversed_result.paths["north"], ("s", "s", "center", "n"))

    def test_three_agents_sharing_one_vertex(self):
        graph = {0: [3], 1: [3], 2: [3], 3: [4, 5, 6], 4: [], 5: [], 6: []}
        tasks = {"a": (0, 4), "b": (1, 5), "c": (2, 6)}
        result = conflict_based_search(graph, tasks, horizon=4)
        self.assert_matches_oracle(graph, tasks, 4, result)
        self.assertEqual(result.sum_of_costs, 9)

    def test_reverse_edge_split_and_high_level_exhaustion(self):
        tasks = {"a": (0, 1), "b": (1, 0)}
        graph = {0: [1, "bay"], 1: [0, "bay"], "bay": [0, 1]}
        result = conflict_based_search(graph, tasks, horizon=2)
        self.assert_matches_oracle(graph, tasks, 2, result)
        self.assertEqual(result.sum_of_costs, 3)

        two_vertices = {0: [1], 1: [0]}
        impossible = conflict_based_search(two_vertices, tasks, horizon=4)
        self.assert_matches_oracle(two_vertices, tasks, 4, impossible)
        self.assertGreater(impossible.high_level_expansions, 0)

    def test_late_goal_constraint_can_require_leaving_and_returning(self):
        graph = {"a": ["g"], "g": ["b", "bay"], "b": [], "bay": ["g"]}
        tasks = {"cross": ("a", "b"), "park": ("g", "g")}
        result = conflict_based_search(graph, tasks, horizon=2)
        self.assert_matches_oracle(graph, tasks, 2, result)
        self.assertEqual(result.paths["park"], ("g", "bay", "g"))
        self.assertEqual(result.sum_of_costs, 4)

    def test_exact_horizon_failure_prunes_only_that_child(self):
        graph = {"a": ["c"], "b": ["c"], "c": ["x", "z"], "x": ["y"], "y": [], "z": []}
        tasks = {"long": ("a", "y"), "short": ("b", "z")}
        result = conflict_based_search(graph, tasks, horizon=3)
        self.assert_matches_oracle(graph, tasks, 3, result)
        self.assertEqual(result.paths["short"], ("b", "b", "c", "z"))
        self.assertEqual(result.sum_of_costs, 6)

    def test_budgets_report_the_interrupted_level(self):
        graph = {"a": ["c"], "b": ["c"], "c": ["x", "y"], "x": [], "y": []}
        tasks = {"left": ("a", "x"), "right": ("b", "y")}
        high = conflict_based_search(graph, tasks, horizon=3, max_high_level_expansions=0)
        self.assertEqual((high.reason, high.budget_level, high.paths, high.sum_of_costs),
                         ("budget_exhausted", "high_level", {}, None))
        self.assertEqual((high.high_level_expansions, high.low_level_expansions), (0, 4))

        # Four root expansions and three in the first child yield a valid
        # sibling. Interrupting the second child still invalidates the proof.
        low = conflict_based_search(graph, tasks, horizon=3, max_low_level_expansions=7)
        self.assertEqual((low.reason, low.budget_level, low.paths, low.sum_of_costs),
                         ("budget_exhausted", "low_level", {}, None))
        self.assertEqual((low.high_level_expansions, low.low_level_expansions), (1, 7))

        exact = conflict_based_search(graph, tasks, horizon=3, max_high_level_expansions=1,
                                      max_low_level_expansions=10)
        self.assert_matches_oracle(graph, tasks, 3, exact)
        self.assertEqual((exact.high_level_expansions, exact.low_level_expansions), (1, 10))

        parked = {"stay": ("a", "a")}
        zero = conflict_based_search(graph, parked, horizon=0, max_high_level_expansions=0,
                                     max_low_level_expansions=0)
        self.assert_matches_oracle(graph, parked, 0, zero)

    def test_directed_and_persistent_model_corner_cases(self):
        graph = {0: [1], 1: [2], 2: []}
        for tasks in ({}, {"backwards": (2, 0)}, {"a": (0, 2), "b": (1, 2)},
                      {"a": (0, 1), "b": (0, 2)}):
            with self.subTest(tasks=tasks):
                result = conflict_based_search(graph, tasks, horizon=3)
                self.assert_matches_oracle(graph, tasks, 3, result)

    def test_exhaustive_two_agent_tasks_on_tiny_directed_graph(self):
        graph = {0: [1, 2], 1: [2, 0], 2: [0]}
        arrangements = tuple(permutations(graph, 2))
        for starts, goals, horizon in product(arrangements, arrangements, range(4)):
            with self.subTest(starts=starts, goals=goals, horizon=horizon):
                tasks = dict(zip(("a", "b"), zip(starts, goals)))
                result = conflict_based_search(graph, tasks, horizon=horizon)
                self.assert_matches_oracle(graph, tasks, horizon, result)

    def test_invalid_model_input_raises(self):
        with self.assertRaisesRegex(ValueError, "horizon"):
            conflict_based_search({}, {}, horizon=-1)
        with self.assertRaisesRegex(ValueError, "max_high_level_expansions"):
            conflict_based_search({}, {}, horizon=0, max_high_level_expansions=-1)
        with self.assertRaisesRegex(ValueError, "max_low_level_expansions"):
            conflict_based_search({}, {}, horizon=0, max_low_level_expansions=True)
        with self.assertRaisesRegex(ValueError, "edge .* unknown vertex"):
            conflict_based_search({"a": ["b"]}, {}, horizon=0)
        with self.assertRaisesRegex(ValueError, "task .* unknown vertex"):
            conflict_based_search({"a": []}, {"r": ("a", "b")}, horizon=0)


if __name__ == "__main__":
    unittest.main()
