"""C91-only F1 acceleration. Embedded in each ROSOrin order's bound HQ entry."""


def install():
    import inspect
    import math
    from contextvars import ContextVar
    from functools import wraps
    from unittest.mock import patch
    from geometry_msgs.msg import Point
    from rclpy.time import Time
    from multi_robot_exploration.control import HeadquartersControl
    import numpy as np
    from scipy import ndimage
    from tools.exp04 import adapter, frontiers

    # F1 requests one seeded component at a time. Label in native code
    # with exactly the original 4-connected free / 8-connected unknown rule.
    detect = frontiers.detect
    cross = ndimage.generate_binary_structure(2, 1)
    square = ndimage.generate_binary_structure(2, 2)

    def detect_single(grid, seeds):
        if len(seeds) != 1 or active.get() is None:
            return detect(grid, seeds)
        (robot, seed), = seeds.items()
        h, w = grid.shape
        if seed is None or not (0 <= seed[0] < h and 0 <= seed[1] < w) or grid[seed] != 0:
            return detect(grid, seeds)
        free, _ = ndimage.label(grid == 0, cross)
        component = free == free[seed]
        edge = (grid < 0) & ndimage.binary_dilation(component, cross)
        labels, count = ndimage.label(edge, square)
        unknown = [[] for _ in range(count)]
        projected = [[] for _ in range(count)]
        # A free cell bordering several clusters belongs to the first one
        # encountered in row-major order. Keep even empty projections.
        claimed = set()
        for i, j in np.argwhere(edge).tolist():
            index = int(labels[i, j]) - 1
            unknown[index].append((i, j))
        for group, cells in zip(unknown, projected):
            for i,j in group:
                for di,dj in frontiers.FOUR:
                    r,c = i+di,j+dj
                    if 0 <= r < h and 0 <= c < w and component[r,c] and (r,c) not in claimed:
                        cells.append((r,c))
                        claimed.add((r,c))
        regions = [frontiers.Region(tuple(group), tuple(sorted(cells)), (robot,))
                   for group,cells in zip(unknown, projected)]
        regions.sort(key=lambda r: (-len(r.projected), r.projected, r.unknown))
        return frontiers.Detection(tuple(regions), {}, int(component.sum()), int(edge.sum()))

    # Only F1 uses one closest admissible point per group. Use its original
    # squared-distance + cell tie-breaker, stopping at the first valid point.
    # An empty group must still go through the original approach/bridge code.
    def first_valid(cells, center, admissible):
        def rank(p):
            return ((p[0]-center[0])**2 + (p[1]-center[1])**2, p)
        for point in sorted(cells, key=rank):
            if admissible(point):
                return [point]
        return []

    # The F1 loop only uses membership and indexing. Keep SciPy's exact
    # distances and predecessor tie-breaking without materializing tens of
    # thousands of Python (row, column) dictionary entries for each search.
    class Costs:
        def __init__(self, costs):
            self.values = costs
            self.finite = np.isfinite(costs)

        def __contains__(self, cell):
            return self.finite[cell]

        def __getitem__(self, cell):
            return float(self.values[cell])

    distances = adapter.allocation.distances
    kernel = inspect.getsource(distances)
    mapping = 'reachable={(int(i//w),int(i%w)):float(costs[i]) for i in np.flatnonzero(np.isfinite(costs))}'
    if kernel.count(mapping) != 1:
        raise ValueError('Unrecognized Dijkstra result conversion')
    namespace = dict(distances.__globals__, Costs=Costs)
    exec(compile(kernel.replace(mapping, 'reachable=Costs(costs.reshape(h,w))'),
                 '<F1 distances>', 'exec'), namespace)
    dense_distances = namespace['distances']

    class Audit(adapter.CandidateAudit):
        # Both caches are private to the current observation, so a new
        # map or seed never consults a preceding decision's grid.
        def inflate(self, cells, w, h, res):
            prior = getattr(self, 'inflation', None)
            if prior is None:
                grid = adapter.frontier.costmap(cells,w,h,res)
                self.inflation = cells, grid.copy()
                return grid
            if np.array_equal(cells, prior[0]):
                return prior[1].copy()
            return adapter.frontier.costmap(cells,w,h,res)

        def distances(self, matrix, start, resolution, return_predecessors=False):
            free = matrix == 0
            prior = getattr(self, 'search', None)
            if prior is None or prior[0] != start or not np.array_equal(free, prior[1]):
                result = dense_distances(matrix, start, resolution, True)
                self.search = start, free, result
            return self.search[2] if return_predecessors else self.search[2][0]

        def approach(self, endpoint, start, predecessors, grid, position, admissible, pose, tolerance):
            # Cache only the first blocked/unknown edge along the predecessor
            # tree. Recheck live goal and peer guards for every candidate.
            w = grid.shape[1]

            def parent(cell):
                return divmod(int(predecessors[cell[0]*w+cell[1]]), w)

            # None = entirely known; False = blocked; tuple = first unknown edge.
            edges = self.edges
            path = []
            cell = endpoint
            while cell not in edges:
                path.append(cell)
                cell = parent(cell)
            edge = edges[cell]
            for nxt in reversed(path):
                if edge is None:
                    required = [nxt]
                    if cell[0] != nxt[0] and cell[1] != nxt[1]:
                        required.extend(((cell[0], nxt[1]), (nxt[0], cell[1])))
                    if any(grid[p] > 0 for p in required):
                        edge = False
                    else:
                        unknown = tuple(p for p in required if grid[p] < 0)
                        if unknown:
                            edge = (cell, unknown)
                edges[nxt] = edge
                cell = nxt
            if edge:
                target, unknown = edge
                while True:
                    if math.dist(position(target),pose[:2]) > tolerance and admissible(target):
                        return target, unknown
                    if target == start:
                        break
                    target = parent(target)

    source = adapter._observation_source()

    def change(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError('Unrecognized F1 candidate source: ' + old)
        source = source.replace(old, new)

    # Keep every original condition. Reject cells using only immutable
    # snapshot criteria before querying live TF / peer / map admissibility.
    start = source.index('return ((not self.planner_goal_admissibility')
    middle = source.index('local[p]==0 and p in local_paths',start)
    end = source.index('>=.5))',middle) + len('>=.5)')
    guards = source[start+len('return ('):middle].strip().removesuffix(' and')
    change(source[start:end], 'return (' + source[middle:end] + ' and ' + guards)
    Audit.first_valid = staticmethod(first_valid)
    for grid in ("m['cells']", 'local', 'routing_shared_cells'):
        change(f'frontier.costmap({grid},w,h,res)', f'audit.inflate({grid},w,h,res)')
    change('reachable=path_costs', 'reachable=path_costs\n        audit.edges={(r,column):None}')
    for matrix in ('local_data', 'routing_data'):
        for suffix in ('', ',return_predecessors=True'):
            call = f'distances({matrix},(r,column),res{suffix})'
            change(call, 'audit.'+call)
    a = source.index('path=[endpoint]')
    b = source.index('robot.pose,self.navigation_goal_tolerance_m)',a)
    change(source[a:b], 'bridge=audit.approach(endpoint,(r,column),predecessors,local_routing_inflated,position,admissible,')
    change('free=[p for p in free if admissible(p)]',
           'free=audit.first_valid(free, center, admissible)')

    active = ContextVar('rosorin_observation', default=None)
    original_point = HeadquartersControl.local_point
    original_install = adapter.install_allocator

    def local_point(node, robot, target):
        cache = active.get()
        if cache is None:
            return original_point(node, robot, target)
        key = (node, robot)
        if key not in cache:
            stamped = node.tf[robot].lookup_transform('map', 'merge_map', Time())
            q = stamped.transform.rotation
            # Only the project's static, axis-aligned map calibration is a
            # pure translation. Keep the TF2 path for all other transforms.
            if (stamped.header.stamp.sec or stamped.header.stamp.nanosec or
                    (q.x,q.y,q.z,q.w) != (0.,0.,0.,1.)):
                return original_point(node, robot, target)
            cache[key] = stamped.transform
        tf = cache[key]
        d = tf.translation
        return Point(x=target[0]+d.x, y=target[1]+d.y, z=d.z), tf.rotation

    def apply(allocator, variant):
        if variant != 'F1':
            return original_install(allocator, variant)
        with patch.multiple(adapter, _observation_source=lambda: source, CandidateAudit=Audit):
            original_install(allocator, variant)
        observe = allocator.get_observation

        @wraps(observe)
        def scoped(self, *args, **kwargs):
            token = active.set({})
            try:
                return observe(self, *args, **kwargs)
            finally:
                # Dispatch, cancellation and all later decisions see live TF.
                active.reset(token)
        allocator.get_observation = scoped

    frontiers.detect = detect_single
    HeadquartersControl.local_point = local_point
    adapter.install_allocator = apply
