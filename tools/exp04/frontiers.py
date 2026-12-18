"""EXP-04 L5 kernels. Cells are (row, column) in the shared map."""

from collections import defaultdict, deque
from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np


FOUR = ((-1, 0), (0, -1), (0, 1), (1, 0))
EIGHT = FOUR + ((-1, -1), (-1, 1), (1, -1), (1, 1))
SPACING_M = .25
RETREAT_M = .30
MAX_VIEWS = 8
# effective_contact_robot.sdf, base_scan. Nav2 goals have zero yaw.
LASER_X_M = -.064
RANGE_MIN_M, RANGE_MAX_M = .12, 10.
BEAMS, ANGLE_MAX = 360, 6.28


@dataclass(frozen=True)
class Region:
    unknown: tuple
    projected: tuple
    robots: tuple


@dataclass(frozen=True)
class Detection:
    regions: tuple
    invalid_seeds: dict
    free_visited: int
    frontier_visited: int


def detect(grid, seeds):
    """Outer BFS on seeded free components, inner BFS on unknown frontiers.

    Only free cells reached from that component can witness an unknown
    frontier cell. Opposite sides of a thin free strip may project to the
    same cell; assign it once, to the first cluster in row-major order.
    """
    h, w = grid.shape
    cells = grid.tolist()
    valid, invalid = {}, {}
    for robot, seed in seeds.items():
        if seed is None:
            invalid[robot] = 'missing_seed'
            continue
        r, c = seed
        if not (0 <= r < h and 0 <= c < w):
            invalid[robot] = 'outside_grid'
        elif cells[r][c] != 0:
            invalid[robot] = 'seed_not_free'
        else:
            valid[robot] = (int(r), int(c))

    visited = set()
    regions = []
    frontier_visited = 0
    for seed in valid.values():
        if seed in visited:
            continue
        component = {seed}
        queue = deque([seed])
        edge = defaultdict(list)
        while queue:
            r, c = queue.popleft()
            for dr, dc in FOUR:
                i, j = r + dr, c + dc
                if 0 <= i < h and 0 <= j < w:
                    if cells[i][j] < 0:
                        edge[i, j].append((r, c))
                    elif cells[i][j] == 0 and (i, j) not in component:
                        component.add((i, j))
                        queue.append((i, j))
        visited.update(component)
        robots = tuple(sorted(k for k, p in valid.items() if p in component))
        frontier_visited += len(edge)
        claimed = set()
        for first in sorted(edge):
            if first not in edge:
                continue
            unknown = []
            projected = set(edge.pop(first))
            queue.append(first)
            while queue:
                r, c = queue.popleft()
                unknown.append((r, c))
                for dr, dc in EIGHT:
                    neighbor = (r + dr, c + dc)
                    if neighbor in edge:
                        projected.update(edge.pop(neighbor))
                        queue.append(neighbor)
            projected.difference_update(claimed)
            claimed.update(projected)
            regions.append(Region(tuple(sorted(unknown)), tuple(sorted(projected)), robots))
    regions.sort(key=lambda region: (-len(region.projected), region.projected, region.unknown))
    return Detection(tuple(regions), invalid, len(visited), frontier_visited)


def sample_views(projected, safe, resolution):
    """Sample the boundary and cardinal retreats into the known safe side.

    Prioritize the point nearest the centroid, then the farthest point from
    the selected set. Use row-major order for ties.
    """
    if not projected:
        return ()
    h, w = safe.shape
    steps = round(RETREAT_M / resolution)
    boundary = set(projected)
    pool = set()
    for r, c in boundary:
        if safe[r, c]:
            pool.add((r, c))
        for dr, dc in FOUR:
            i, j = r + steps * dr, c + steps * dc
            if (0 <= i < h and 0 <= j < w and safe[i, j]
                    and all(safe[r+k*dr, c+k*dc] and (r+k*dr, c+k*dc) not in boundary
                            for k in range(1, steps+1))):
                pool.add((i, j))
    if not pool:
        return ()
    center = tuple(sum(axis)/len(projected) for axis in zip(*projected))
    selected = [min(pool, key=lambda p: (math.dist(p, center), p))]
    while len(selected) < MAX_VIEWS:
        distance, point = min(((-min(math.dist(p, q) for q in selected), p) for p in pool))
        if -distance * resolution < SPACING_M:
            break
        selected.append(point)
    return tuple(selected)


@lru_cache(maxsize=1)
def _beam_cells(resolution, columns):
    """Grid DDA from the physical laser offset, recording cell entry ranges."""
    x, y = .5 + LASER_X_M / resolution, .5
    rays = []
    for angle in np.linspace(0., ANGLE_MAX, BEAMS):
        dx, dy = math.cos(angle), math.sin(angle)
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        c, r = math.floor(x), math.floor(y)
        tx = (c + (sx > 0) - x) / dx if dx else math.inf
        ty = (r + (sy > 0) - y) / dy if dy else math.inf
        distance = 0.
        ray = []
        while distance * resolution <= RANGE_MAX_M:
            ray.append((r, c, distance * resolution))
            distance = min(tx, ty)
            if tx == distance:
                c += sx
                tx += 1 / abs(dx)
            if ty == distance:
                r += sy
                ty += 1 / abs(dy)
        rays.append(ray)
    width = max(map(len, rays))
    # Repeating a final cell cannot change the first non-free intersection.
    table = np.array([ray + [ray[-1]]*(width-len(ray)) for ray in rays])
    dr, dc = table[:, :, 0].astype(int), table[:, :, 1].astype(int)
    pad = int(np.abs(table[:, :, :2]).max())
    offsets = (dr + pad) * (columns + 2 * pad) + dc + pad
    return pad, offsets, dr, dc, table[:, :, 2] >= RANGE_MIN_M


@lru_cache(maxsize=1)
def _padded_grid(data, dtype, shape, pad):
    # Key on the map contents so changes to a writable input cannot reuse old hits.
    grid = np.frombuffer(data, dtype=dtype).reshape(shape)
    return np.pad(grid, pad, constant_values=1).ravel()


def visible_unknown(raw_grid, cell, resolution):
    """Unique first unknown hits on uninflated occupancy, with near-field occlusion."""
    pad, offsets, dr, dc, in_range = _beam_cells(resolution, raw_grid.shape[1])
    padded = _padded_grid(raw_grid.tobytes(), raw_grid.dtype, raw_grid.shape, pad)
    # Shift the view, not every beam. The occupied border stops a ray on exit.
    start = cell[0] * (raw_grid.shape[1] + 2 * pad) + cell[1]
    samples = padded[start:]
    beams = np.arange(BEAMS)
    # Most rays terminate near the viewpoint. Scan the entire tail only for
    # rays that traversed the first block without a hit.
    block = 48
    near = samples[offsets[:, :block]] != 0
    first = near.argmax(axis=1)
    pending = beams[~near[beams, first]]
    if pending.size and offsets.shape[1] > block:
        far = samples[offsets[pending, block:]] != 0
        first[pending] = block + far.argmax(axis=1)
    # argmax returns zero for an entirely free block, so check occupancy too.
    usable = (samples[offsets[beams, first]] < 0) & in_range[beams, first]
    hit = beams[usable], first[usable]
    return frozenset(zip((dr[hit] + cell[0]).tolist(), (dc[hit] + cell[1]).tolist()))
