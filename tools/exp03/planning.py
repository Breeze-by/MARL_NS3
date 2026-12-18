"""Fixed-priority Cooperative A* for the EXP-03 discrete graph model."""

from collections import deque
from collections.abc import Hashable, Mapping, Sequence
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count, pairwise
from typing import Generic, Literal, TypeVar


Vertex = TypeVar("Vertex", bound=Hashable)
Agent = TypeVar("Agent", bound=Hashable)
Reason = Literal["solved", "no_path", "horizon_exhausted", "budget_exhausted"]


@dataclass(frozen=True)
class PlanResult(Generic[Agent, Vertex]):
    paths: dict[Agent, tuple[Vertex, ...]]
    reason: Reason
    failed_agent: Agent | None
    expansions: int


class _Reservations(Generic[Vertex]):
    def __init__(self) -> None:
        self.vertices: set[tuple[Vertex, int]] = set()
        self.moves: set[tuple[Vertex, Vertex, int]] = set()
        self.goals: dict[Vertex, int] = {}
        self.last_visit: dict[Vertex, int] = {}
        self.latest_arrival = 0

    def add(self, path: tuple[Vertex, ...]) -> None:
        arrival = len(path) - 1
        self.goals[path[-1]] = arrival
        self.latest_arrival = max(self.latest_arrival, arrival)
        for step, (source, target) in enumerate(pairwise(path)):
            self.vertices.add((source, step))
            self.moves.add((source, target, step))
            self.last_visit[source] = max(self.last_visit.get(source, -1), step)

    def occupied(self, vertex: Vertex, step: int) -> bool:
        arrival = self.goals.get(vertex)
        return (arrival is not None and step >= arrival) or (vertex, step) in self.vertices


def _distances_to_goal(
    incoming: Mapping[Vertex, Sequence[Vertex]], goal: Vertex
) -> dict[Vertex, int]:
    distances = {goal: 0}
    queue = deque([goal])
    while queue:
        vertex = queue.popleft()
        for predecessor in incoming[vertex]:
            if predecessor not in distances:
                distances[predecessor] = distances[vertex] + 1
                queue.append(predecessor)
    return distances


def _search(
    adjacency: Mapping[Vertex, tuple[Vertex, ...]],
    incoming: Mapping[Vertex, Sequence[Vertex]],
    start: Vertex,
    goal: Vertex,
    reservations: _Reservations[Vertex],
    horizon: int,
    budget: int | None,
) -> tuple[Reason, tuple[Vertex, ...], int]:
    if reservations.occupied(start, 0) or goal in reservations.goals:
        return "no_path", (), 0

    distances = _distances_to_goal(incoming, goal)
    if start not in distances:
        return "no_path", (), 0

    # After the final prior arrival, any feasible continuation can be simple.
    complete_horizon = reservations.latest_arrival + len(adjacency) - 1
    search_horizon = min(horizon, complete_horizon)
    last_goal_visit = reservations.last_visit.get(goal, -1)

    serial = count()
    queue = [(max(distances[start], last_goal_visit + 1), distances[start],
              next(serial), start, 0)]
    parents: dict[tuple[Vertex, int], tuple[Vertex, int] | None] = {(start, 0): None}
    expansions = 0
    while queue:
        lower_bound, _, _, vertex, step = heappop(queue)
        if lower_bound > search_horizon:
            reason = "horizon_exhausted" if horizon < complete_horizon else "no_path"
            return reason, (), expansions

        state = (vertex, step)
        if vertex == goal and step > last_goal_visit:
            path = []
            cursor: tuple[Vertex, int] | None = state
            while cursor is not None:
                path.append(cursor[0])
                cursor = parents[cursor]
            return "solved", tuple(reversed(path)), expansions

        if budget is not None and expansions >= budget:
            return "budget_exhausted", (), expansions
        expansions += 1

        next_step = step + 1
        for target in (*adjacency[vertex], vertex):
            successor = (target, next_step)
            if successor in parents or target not in distances:
                continue
            if reservations.occupied(target, next_step) or (target, vertex, step) in reservations.moves:
                continue
            parents[successor] = state
            distance = distances[target]
            lower_bound = max(next_step + distance, last_goal_visit + 1)
            heappush(queue, (lower_bound, distance, next(serial), target, next_step))

    return "no_path", (), expansions


def cooperative_astar(
    graph: Mapping[Vertex, Sequence[Vertex]],
    tasks: Mapping[Agent, tuple[Vertex, Vertex]],
    *,
    priority: Sequence[Agent],
    horizon: int,
    max_expansions: int | None = None,
) -> PlanResult[Agent, Vertex]:
    """Plan agents in the supplied order on a directed, unit-cost graph.

    Supply an adjacency entry for every vertex and list each task ID once in
    priority. Paths start at step 0, repeat vertices for waits, and implicitly
    occupy their last vertex forever. Success requires arrival by the inclusive
    horizon. Equal-cost ties use remaining distance then adjacency order, with
    wait considered after moves.

    The optional budget counts expanded nonterminal states across all agents.
    ``no_path`` is relative to the frozen higher-priority paths. A horizon or
    budget failure indicates a truncated search. On any failure, returned
    paths are the successful higher-priority prefix for diagnostics.
    """
    if type(horizon) is not int or horizon < 0:
        raise ValueError("horizon must be a nonnegative integer")
    if max_expansions is not None and (type(max_expansions) is not int or max_expansions < 0):
        raise ValueError("max_expansions must be a nonnegative integer or None")
    if len(priority) != len(tasks) or set(priority) != tasks.keys():
        raise ValueError("priority must contain every task ID exactly once")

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

    paths: dict[Agent, tuple[Vertex, ...]] = {}
    reservations: _Reservations[Vertex] = _Reservations()
    expansions = 0
    for agent in priority:
        start, goal = tasks[agent]
        budget = None if max_expansions is None else max_expansions - expansions
        reason, path, expanded = _search(adjacency, incoming, start, goal, reservations, horizon, budget)
        expansions += expanded
        if reason != "solved":
            return PlanResult(paths, reason, agent, expansions)
        paths[agent] = path
        reservations.add(path)

    return PlanResult(paths, "solved", None, expansions)
