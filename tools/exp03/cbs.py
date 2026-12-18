"""Discrete Conflict-Based Search following Sharon et al. (2015), Algorithm 2."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from typing import Generic, Literal

from .planning import Agent, Vertex, _distances_to_goal


Reason = Literal["optimal_within_horizon", "infeasible_within_horizon", "budget_exhausted"]
BudgetLevel = Literal["high_level", "low_level"]
# A constraint is (step, vertex) or (departure_step, source, target).
_Constraint = tuple[int, Vertex] | tuple[int, Vertex, Vertex]
_Branch = tuple[int, _Constraint[Vertex]]


@dataclass(frozen=True)
class CBSResult(Generic[Agent, Vertex]):
    paths: dict[Agent, tuple[Vertex, ...]]
    reason: Reason
    sum_of_costs: int | None
    horizon: int
    high_level_expansions: int
    low_level_expansions: int
    budget_level: BudgetLevel | None


def _first_conflict(
    paths: tuple[tuple[Vertex, ...], ...],
) -> tuple[_Branch[Vertex], _Branch[Vertex]] | None:
    positions = tuple(path[0] for path in paths)
    for step in range(max(map(len, paths), default=0)):
        occupied = {}
        for agent, vertex in enumerate(positions):
            if vertex in occupied:
                constraint = (step, vertex)
                return (occupied[vertex], constraint), (agent, constraint)
            occupied[vertex] = agent

        following = tuple(path[min(step + 1, len(path) - 1)] for path in paths)
        moves = {}
        for agent, (source, target) in enumerate(zip(positions, following)):
            if source == target:
                continue
            if (target, source) in moves:
                return (moves[target, source], (step, target, source)), (agent, (step, source, target))
            moves[source, target] = agent
        positions = following
    return None


def _shortest_path(
    adjacency: Mapping[Vertex, tuple[Vertex, ...]],
    distances: Mapping[Vertex, int],
    start: Vertex,
    goal: Vertex,
    constraints: frozenset[_Constraint[Vertex]],
    horizon: int,
    budget: int | None,
) -> tuple[tuple[Vertex, ...] | None, int, bool]:
    if (0, start) in constraints or start not in distances:
        return None, 0, False
    # CBS generates no edge constraints on waits. Only vertex bans can forbid
    # staying at the goal, and arrival must be strictly after the last such ban.
    first_safe_arrival = 1 + max((row[0] for row in constraints
                                  if len(row) == 2 and row[1] == goal), default=-1)
    lower_bound = max(distances[start], first_safe_arrival)
    if lower_bound > horizon:
        return None, 0, False

    serial = count()
    queue = [(lower_bound, distances[start], next(serial), start, 0)]
    parents: dict[tuple[Vertex, int], tuple[Vertex, int] | None] = {(start, 0): None}
    expansions = 0
    while queue:
        _, _, _, vertex, step = heappop(queue)
        state = (vertex, step)
        if vertex == goal and step >= first_safe_arrival:
            path = []
            cursor: tuple[Vertex, int] | None = state
            while cursor is not None:
                path.append(cursor[0])
                cursor = parents[cursor]
            return tuple(reversed(path)), expansions, False

        if budget is not None and expansions >= budget:
            return None, expansions, True
        expansions += 1

        next_step = step + 1
        for target in (*adjacency[vertex], vertex):
            successor = (target, next_step)
            if successor in parents or target not in distances:
                continue
            if (next_step, target) in constraints or (step, vertex, target) in constraints:
                continue
            distance = distances[target]
            lower_bound = max(next_step + distance, first_safe_arrival)
            if lower_bound <= horizon:
                parents[successor] = state
                heappush(queue, (lower_bound, distance, next(serial), target, next_step))

    return None, expansions, False


def conflict_based_search(
    graph: Mapping[Vertex, Sequence[Vertex]],
    tasks: Mapping[Agent, tuple[Vertex, Vertex]],
    *,
    horizon: int,
    max_high_level_expansions: int | None = None,
    max_low_level_expansions: int | None = None,
) -> CBSResult[Agent, Vertex]:
    """Minimize sum of final arrival steps on the directed, unit-cost graph.

    Paths start at step zero and hold their final vertices indefinitely. Every
    final arrival must occur by the inclusive ``horizon``. Both definitive
    outcomes apply to this bounded model. On failure, paths and cost are empty.

    The high-level budget counts conflicted nodes selected for branching. The
    low-level budget counts nonterminal A* expansions across all searches.
    A budget interruption aborts the solve, including one during a child replan.
    Task and adjacency order provide deterministic ties. Task order does not
    constrain the feasible solutions.
    """
    for name, limit in (("horizon", horizon),
                        ("max_high_level_expansions", max_high_level_expansions),
                        ("max_low_level_expansions", max_low_level_expansions)):
        if (limit is None and name == "horizon") or (limit is not None and (type(limit) is not int or limit < 0)):
            raise ValueError(f"{name} must be a nonnegative integer")

    adjacency = {vertex: tuple(neighbors) for vertex, neighbors in graph.items()}
    incoming: dict[Vertex, list[Vertex]] = {vertex: [] for vertex in adjacency}
    for vertex, neighbors in adjacency.items():
        for neighbor in neighbors:
            if neighbor not in incoming:
                raise ValueError(f"edge {vertex!r} -> {neighbor!r} references an unknown vertex")
            incoming[neighbor].append(vertex)
    for agent, (start, goal) in tasks.items():
        if start not in adjacency or goal not in adjacency:
            raise ValueError(f"task {agent!r} references an unknown vertex")

    endpoints = tuple(tasks.values())
    high_expansions = low_expansions = 0

    def failure(reason: Reason, budget_level: BudgetLevel | None = None) -> CBSResult[Agent, Vertex]:
        return CBSResult({}, reason, None, horizon, high_expansions, low_expansions, budget_level)

    if (len({start for start, _ in endpoints}) != len(endpoints)
            or len({goal for _, goal in endpoints}) != len(endpoints)):
        return failure("infeasible_within_horizon")

    distances = tuple(_distances_to_goal(incoming, goal) for _, goal in endpoints)

    def replan(agent: int, constraints: frozenset[_Constraint[Vertex]]) -> tuple[tuple[Vertex, ...] | None, bool]:
        nonlocal low_expansions
        budget = None if max_low_level_expansions is None else max_low_level_expansions - low_expansions
        start, goal = endpoints[agent]
        path, expanded, interrupted = _shortest_path(adjacency, distances[agent], start, goal,
                                                     constraints, horizon, budget)
        low_expansions += expanded
        return path, interrupted

    root_constraints: tuple[frozenset[_Constraint[Vertex]], ...] = tuple(frozenset() for _ in endpoints)
    root_paths = []
    for agent, constraints in enumerate(root_constraints):
        path, interrupted = replan(agent, constraints)
        if interrupted:
            return failure("budget_exhausted", "low_level")
        if path is None:
            return failure("infeasible_within_horizon")
        root_paths.append(path)

    serial = count()
    root_cost = sum(len(path) - 1 for path in root_paths)
    queue = [(root_cost, next(serial), root_constraints, tuple(root_paths))]
    seen = {root_constraints}
    while queue:
        cost, _, constraints, paths = heappop(queue)
        conflict = _first_conflict(paths)
        if conflict is None:
            return CBSResult(dict(zip(tasks, paths)), "optimal_within_horizon", cost, horizon,
                             high_expansions, low_expansions, None)
        if max_high_level_expansions is not None and high_expansions >= max_high_level_expansions:
            return failure("budget_exhausted", "high_level")
        high_expansions += 1

        for agent, prohibition in conflict:
            agent_constraints = constraints[agent] | {prohibition}
            child = constraints[:agent] + (agent_constraints,) + constraints[agent + 1:]
            if child in seen:
                continue
            seen.add(child)
            path, interrupted = replan(agent, agent_constraints)
            if interrupted:
                return failure("budget_exhausted", "low_level")
            if path is not None:
                child_paths = paths[:agent] + (path,) + paths[agent + 1:]
                child_cost = cost + len(path) - len(paths[agent])
                heappush(queue, (child_cost, next(serial), child, child_paths))

    return failure("infeasible_within_horizon")
