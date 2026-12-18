"""Conservative route overlap and entry/exit witnesses in the common map."""
import math

import numpy as np
from scipy.spatial.distance import cdist

from tools.exp03.resource_leasing import RADIUS_M, footprint_gap, swept_path_touches
from .explore_config import BODY, ENVELOPE, GOAL_TOLERANCE

SIDES = ('xmin', 'ymin', 'xmax', 'ymax')
GRID_STEP = .05
# Require a full footprint-wide cross section, with both waiting positions
# outside the stopping envelope and the two goals beyond the crossing.
HALF_WIDTH = .25


def gap(box, xy):
    return footprint_gap(box, xy[:2]) + RADIUS_M - BODY


def touches(box, route, *, radius=ENVELOPE):
    pad = radius - RADIUS_M
    return swept_path_touches((box[0]-pad, box[1]-pad, box[2]+pad, box[3]+pad), route)


def side_distances(box, xy):
    x, y = xy[:2]
    return (box[0]-x, box[1]-y, x-box[2], y-box[3])


def beyond(box, xy, side, radius=BODY):
    return side_distances(box, xy)[SIDES.index(side)] > radius


def crossing_sides(box, route):
    """Use the actual planned approach and exit, rather than a goal chord."""
    if not route or not touches(box, route, radius=BODY):
        return None
    ends = []
    for direction in (route, reversed(route)):
        last = None
        for p in direction:
            distances = side_distances(box, p)
            outside = max(distances)
            if outside <= BODY:
                break
            last = SIDES[distances.index(outside)]
        if last is None:
            return None
        ends.append(last)
    if ends[0] == ends[1]:
        return None
    return tuple(ends)


def _points(route):
    """Retain every original turn; fill sparse plan spans for sweep testing."""
    points = np.asarray(route, dtype=float)[:, :2]
    steps = np.maximum(1, np.ceil(np.linalg.norm(np.diff(points, axis=0), axis=1) / GRID_STEP).astype(int))
    if np.any(steps > 1):
        start = np.repeat(points[:-1], steps, axis=0)
        change = np.repeat(np.diff(points, axis=0) / steps[:, None], steps, axis=0)
        fraction = np.arange(len(start)) - np.repeat(np.cumsum(steps) - steps, steps)
        points = np.vstack((start + change*fraction[:, None], points[-1]))
    return points


def conflict(left, right):
    """Return a conflict screen and, when feasible, a shared passage.

    The outer interference envelope includes travel through a stop. The
    handover rectangle is the interior overlap that both vehicles can
    actually traverse, clear and approach from a safe standing position.
    One lease covers the entire approach, overlap and exit, not just this
    measured cross section. Tangent paths and blocked exits cannot witness
    a through movement.
    """
    a, b = _points(left), _points(right)
    distances = cdist(a, b)
    minimum = float(distances.min())
    if minimum > 2*ENVELOPE + GRID_STEP:
        return None
    # Distinguish prospective interference from nearby diverging starts.
    ai, bi = np.nonzero(distances <= 2*ENVELOPE + GRID_STEP)
    centers = (a[ai]+b[bi]) * .5
    raw = [*centers.min(axis=0), *centers.max(axis=0)]
    info = dict(minimum_m=minimum, interference_bounds=list(map(float, raw)),
                bounds=None, reason='insufficient_exit_or_wait_clearance')
    # An axis-aligned face must be accessible on both sides of each route.
    # Leave a stationary/stop margin at starts and an XY-tolerance margin
    # beyond exits. Validate the measured terminal footprint independently.
    terminals = np.stack([a[0], b[0], a[-1], b[-1]])
    radii = np.array([ENVELOPE, ENVELOPE, ENVELOPE+GOAL_TOLERANCE, ENVELOPE+GOAL_TOLERANCE])
    offsets = terminals[None, :, :] - centers[:, None, :]
    slack = np.max(np.abs(offsets), axis=2) - radii - HALF_WIDTH
    valid = (slack.min(axis=1) > 0) & (distances[ai,bi] <= 2*BODY + GRID_STEP)
    if not np.any(valid):
        # Only a route within the actual body or peer protection band needs
        # to wait for a closer endpoint. Additional brake margin on its own
        # is recorded as near clearance, never as an actual crossing.
        if minimum >= .55:
            info['reason'] = 'stopping_envelopes_only'
        return info
    # Prefer a deep actual crossing, breaking ties by available room.
    best = np.argmax(np.where(valid, slack.min(axis=1)-distances[ai,bi], -np.inf))
    center = centers[best]
    low, high = centers[valid].min(axis=0)-HALF_WIDTH, centers[valid].max(axis=0)+HALF_WIDTH
    # Keep the starting and terminal faces outside even for bent corridors.
    for point, radius in zip(terminals, radii):
        axis = int(np.argmax(np.abs(point-center)))
        if point[axis] < center[axis]:
            low[axis] = max(low[axis], min(point[axis]+radius+.025, center[axis]-HALF_WIDTH))
        else:
            high[axis] = min(high[axis], max(point[axis]-radius-.025, center[axis]+HALF_WIDTH))
    box = tuple(map(float, (*low, *high)))
    if any(crossing_sides(box, route) is None for route in (left, right)):
        info['reason'] = 'no_directional_passage'
        return info
    info.update(bounds=box, reason='shared_crossing')
    return info


def path_distance(xy, path):
    """Distance to the nearest segment of the verified live Nav2 plan."""
    from tools.exp03.exploration_fence import _segment_distance
    return min((_segment_distance(xy, a, b) for a, b in zip(path, path[1:])),
               default=math.dist(xy, path[0]))
