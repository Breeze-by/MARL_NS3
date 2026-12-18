"""EXP-04 L5 variants inside the original room-counterflow observation.

Only the supplied allocator class is changed. The frozen source, geometry
scope, original reachability checks and downstream dispatch stay in place.
"""
import ast
import inspect
import linecache
from functools import lru_cache
from textwrap import dedent, indent
from time import perf_counter

import numpy as np

from multi_robot_exploration import allocation, frontier
from room_coordination import route_admission
from . import frontiers


class CandidateAudit:
    def __init__(self, variant, allocator):
        self.variant = variant
        self.grid = allocator.map and allocator.map['cells']
        self.resolution = allocator.map and allocator.map['resolution']
        self.robots = {}
        self.groups = {}
        self.reachable = {}
        self.generated = {}
        self.raw = {}
        self.visible = {}

    def begin(self, robot, data):
        self.robot = robot
        self.stats = self.robots[robot] = dict(detected=0, projected=0, retained=0, no_shared_path=0,
            no_admissible_view=0, approach=0, sampled=0, samples_rejected=0, before_dedup=0,
            legal_boundary_groups=0, missed_legal_groups=0, retreat_only_groups=0,
            groups_before_cap=0, groups_after_cap=0, extra_lost_at_cap=0,
            before_cap=0, after_cap=0, lost_at_cap=0, route_rejected=0, detection_ms=0.)
        self.reachable[robot] = set()
        self.generated[robot] = []
        self.raw[robot] = []
        self.safe = None
        if self.variant == 'F0':
            start = perf_counter()
            _, groups = frontier.assign_groups(frontier.frontierB(data))
            self._record(groups, start)
            return groups
        return {}

    def _record(self, groups, start):
        self.stats.update(detected=len(groups), projected=sum(map(len, groups.values())),
                          retained=sum(len(g) > 2 for g in groups.values()),
                          detection_ms=(perf_counter() - start) * 1000)
        self.groups[self.robot] = groups

    def wfd(self, shared, routing, seed):
        # Use the F0 seed/self-body connection, before per-peer route masking.
        start = perf_counter()
        grid = np.where(routing == 0, 0, np.where(shared < 0, -1, 1)).astype(np.int8)
        found = frontiers.detect(grid, {self.robot: seed})
        groups = {i: region.projected for i, region in enumerate(found.regions, 1)}
        self._record(groups, start)
        self.stats.update(unknown_side=sum(len(region.unknown) for region in found.regions),
                          free_visited=found.free_visited, frontier_visited=found.frontier_visited)
        return [(i, group) for i, group in groups.items() if len(group) > 2]

    def gain(self, cell):
        if cell not in self.visible:
            self.visible[cell] = frontiers.visible_unknown(self.grid, cell, self.resolution)
        return len(self.visible[cell]) * self.resolution ** 2

    def points(self, group, cells, center, shared_free, free, metadata, shared_costs, local_costs,
               shared_grid, local_grid, admissible, position):
        if not shared_free:
            self.stats['no_shared_path'] += 1
            return ()
        self.reachable[self.robot].update(shared_free)
        if metadata:
            self.stats['approach'] += 1
            return [(free[0], metadata)]
        if free:
            self.stats['legal_boundary_groups'] += 1
        if self.variant != 'F2':
            if not free:
                self.stats['no_admissible_view'] += 1
                return ()
            return [(min(free, key=lambda p: ((p[0]-center[0])**2 + (p[1]-center[1])**2, p)), {})]

        if self.safe is None:
            self.safe = np.zeros(self.grid.shape, dtype=bool)
            reachable = list(shared_costs.keys() & local_costs.keys())
            if reachable:
                self.safe[tuple(zip(*reachable))] = True
            self.safe &= (shared_grid == 0) & (local_grid == 0)
        points = frontiers.sample_views(cells, self.safe, self.resolution)
        self.stats['sampled'] += len(points)
        views = []
        for p in points:
            if not self.safe[p] or not admissible(p):
                self.stats['samples_rejected'] += 1
                continue
            gain = self.gain(p)
            source = min(cells, key=lambda q: ((p[0]-q[0])**2 + (p[1]-q[1])**2, q))
            views.append((p, dict(kind='frontier', shared_frontier_position=position(source),
                                  remaining_shared_path_m=0., unknown_boundary_cells=(),
                                  visible_unknown_area_m2=gain)))
        if not views:
            self.stats['no_admissible_view'] += 1
            if free:
                self.stats['missed_legal_groups'] += 1
        elif not free:
            self.stats['retreat_only_groups'] += 1
        return sorted(views, key=lambda item: (-item[1]['visible_unknown_area_m2'], local_costs[item[0]], item[0]))

    def budget(self, raw, selected):
        self.generated[self.robot] = raw
        ranked = [c for c in raw if c['index'] in selected]
        if self.variant == 'F2':
            # One representative per WFD region before additional viewpoints.
            seen, primary, extra = set(), [], []
            for c in ranked:
                (extra if c['group_id'] in seen else primary).append(c)
                seen.add(c['group_id'])
            def rank(c):
                x, y = c['position']
                return -c['visible_unknown_area_m2'], c['path_cost_estimate_m'], y, x
            ranked = sorted(primary, key=rank) + sorted(extra, key=rank)
        self.raw[self.robot] = ranked
        groups = {c['group_id'] for c in ranked}
        kept = {c['group_id'] for c in ranked[:5]}
        self.stats.update(before_dedup=len(raw), before_cap=len(ranked), after_cap=min(5, len(ranked)),
                          groups_before_cap=len(groups), groups_after_cap=len(kept),
                          extra_lost_at_cap=max(0, len(ranked)-5) - (len(groups)-len(kept)),
                          lost_at_cap=max(0, len(ranked)-5))
        return ranked[:5]

    def finish(self, allocator, candidates):
        for c in candidates:
            if not c['valid']:
                self.robots[c['robot']]['route_rejected'] += 1
        allocator.exp04_audit = self
        allocator.event('exp04_candidates', variant=self.variant, map_version=allocator.map_version,
                        decision_id=allocator.decision_id, stages=self.robots,
                        candidates=[dict(c) for c in candidates])


@lru_cache(maxsize=1)
def _observation_source():
    # The installed C0 method is compiled and has no recoverable source lines.
    # Read the original class definition and pass the modified method back
    # through the project's own C0 installer, which also checks its anchors.
    text = inspect.getsource(allocation.Allocator)
    method = next(node for node in ast.parse(text).body[0].body
                  if isinstance(node, ast.FunctionDef) and node.name == 'get_observation')
    source = dedent(ast.get_source_segment(text, method, padded=True))

    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError(f'EXP-04 observation seam changed: {old}')
        source = source.replace(old, new)

    replace('    self.decision_id += 1',
            '    self.decision_id += 1\n    audit = CandidateAudit(EXP04_VARIANT, self)')
    replace('data,groups=frontier.assign_groups(frontier.frontierB(data))',
            'groups = audit.begin(robot.name, data)')
    replace('        if peer_blocked is not None:',
            """        if EXP04_VARIANT != 'F0':
            groups = audit.wfd(shared_inflated, routing_data, (r, column))
        if peer_blocked is not None:""")
    start = source.index('            if not free:\n')
    build = source.index('            target=((cc+.5)', start)
    end = source.index('            candidates.append(candidate)', build) + len('            candidates.append(candidate)')
    block = source[build:end]
    source = source[:start] + """            for (rr, cc), metadata in audit.points(
                    group_id, cells, center, shared_free, free, metadata, path_costs, local_paths,
                    shared_inflated, local_inflated, admissible, position):
                if EXP04_VARIANT == 'F2' and metadata.get('kind') == 'approach':
                    metadata['visible_unknown_area_m2'] = audit.gain((rr, cc))
""" + indent(block, '    ') + source[end:]
    replace("[c for c in raw if c['index'] in selected][:5]", 'audit.budget(raw, selected)')
    replace('    for robot in robot_rows:', '    audit.finish(self, candidates)\n    for robot in robot_rows:')
    return source + '\n'


def install_allocator(allocator_class, variant):
    """Install after C0, before the instance's candidate_costmap_scope wrapper."""
    if variant not in ('F0', 'F1', 'F2'):
        raise ValueError('Unknown EXP-04 frontier variant')
    scope = allocator_class.get_observation.__globals__
    if scope.get('REVISION') != route_admission.REVISION:
        raise ValueError('EXP-04 requires the original room-counterflow-v1 observation')
    namespace = dict(scope, CandidateAudit=CandidateAudit, EXP04_VARIANT=variant)
    source = _observation_source()
    filename = f'<exp04-{variant}-observation>'
    linecache.cache[filename] = len(source), None, source.splitlines(True), filename
    try:
        exec(compile(source, filename, 'exec'), namespace)
        allocator_class.get_observation = namespace['get_observation']
        route_admission.install_allocator(allocator_class)
    finally:
        del linecache.cache[filename]
