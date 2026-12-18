"""Fixed-fixture resource profile and geometric occupancy checks."""

from dataclasses import dataclass
import math


PROFILE = 'exp03-resource-lease-v1'
FRAME = 'merge_map'
ROBOTS = ('tb1', 'tb2', 'tb3')
NAV_RADIUS_M = .25
# The six EXP-02 S01/S02 archives showed <=.021 m between normal common pose
# and nearest independent truth (<=.06 s stamp skew). Use .05 m for this fixture.
POSITION_MARGIN_M = .05
RADIUS_M = NAV_RADIUS_M + POSITION_MARGIN_M
MONITOR_PERIOD_S = .10
MAX_POSE_AGE_S = .25
MAX_CLEAR_GAP_S = .25
CLEAR_SAMPLES = 3


@dataclass(frozen=True)
class Resource:
    bounds: tuple
    chains: tuple


@dataclass(frozen=True)
class Profile:
    resources: dict
    by_goal: dict


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def bounds(value):
    if (not isinstance(value, list) or len(value) != 4 or not all(map(finite, value))
            or value[0] >= value[2] or value[1] >= value[3]):
        raise ValueError('Resource bounds must be [xmin, ymin, xmax, ymax]')
    return tuple(value)


def load_profile(workorder):
    """Validate a parsed EXP-02 fixed workorder plus the opt-in C1 profile."""
    config = workorder.get('resource_leasing')
    if (not isinstance(config, dict) or set(config) != {'version', 'frame', 'resources'}
            or config['version'] != PROFILE or config['frame'] != FRAME
            or workorder.get('mode', 'fixed') != 'fixed'
            or workorder.get('frame_id', FRAME) != FRAME):
        raise ValueError(f'{PROFILE} requires a fixed workorder and {FRAME} resource_leasing')
    goals = {}
    for index, row in enumerate(workorder['goals'], 1):
        goal_id = row.get('goal_id', str(index))
        if (not isinstance(goal_id, str) or not goal_id.strip() or goal_id in goals
                or row['robot'] not in ROBOTS or row.get('frame', FRAME) != FRAME
                or not all(finite(row[key]) for key in ('x', 'y', 'release_g')) or row['release_g'] < 0):
            raise ValueError(f'Invalid fixed goal at row {index}')
        goals[goal_id] = (row['robot'], row['release_g'], index)
    declared = {row['id']: bounds(row['bounds']) for row in workorder['resources']}
    specs = config['resources']
    if not isinstance(specs, dict) or not specs or set(specs) != set(declared):
        raise ValueError('C1 expected resources must match the fixed fixture resources')
    resources, by_goal = {}, {}
    for name, spec in specs.items():
        if (not isinstance(name, str) or not name.strip() or not isinstance(spec, dict)
                or set(spec) not in ({'bounds', 'goal_ids'}, {'bounds', 'goal_chains'})):
            raise ValueError('Each resource requires bounds and either goal_ids or goal_chains')
        box = bounds(spec['bounds'])
        if box != declared[name]:
            raise ValueError(f'C1 bounds differ from fixture bounds for {name}')
        chains = spec.get('goal_chains')
        if 'goal_ids' in spec and isinstance(spec['goal_ids'], list):
            chains = [[goal_id] for goal_id in spec['goal_ids']]
        if not isinstance(chains, list) or not chains:
            raise ValueError(f'{name} requires at least one explicit goal chain')
        for chain_index, chain in enumerate(chains):
            if not isinstance(chain, list) or not chain:
                raise ValueError(f'{name} has an empty or malformed goal chain')
            rows = []
            for leg, goal_id in enumerate(chain):
                if not isinstance(goal_id, str) or goal_id not in goals or goal_id in by_goal:
                    raise ValueError(f'{name} has unknown or repeated goal ID {goal_id!r}')
                by_goal[goal_id] = (name, chain_index, leg)
                rows.append(goals[goal_id])
            if len({row[0] for row in rows}) != 1 or rows != sorted(rows):
                raise ValueError(f'{name} chains require one robot and workorder release order')
        resources[name] = Resource(box, tuple(map(tuple, chains)))
    return Profile(resources, by_goal)


def footprint_gap(box, xy):
    """Signed disk clearance from the closed resource rectangle, in metres."""
    xmin, ymin, xmax, ymax = box
    x, y = xy
    return math.hypot(max(xmin-x, 0, x-xmax), max(ymin-y, 0, y-ymax)) - RADIUS_M


def swept_path_touches(box, points):
    """Conservatively test a continuous path against the radius-expanded box."""
    for start, end in zip(points, points[1:]):
        lo, hi = 0., 1.
        for i in (0, 1):
            low, high = box[i] - RADIUS_M, box[i+2] + RADIUS_M
            delta = end[i] - start[i]
            if delta:
                a, b = sorted(((low-start[i])/delta, (high-start[i])/delta))
                lo, hi = max(lo, a), min(hi, b)
            elif not low <= start[i] <= high:
                break
        else:
            if lo <= hi:
                return True
    return len(points) == 1 and footprint_gap(box, points[0]) <= 0
