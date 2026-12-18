"""Opt-in endpoint selection for new EXP-02 fixed workorders on ROS-direct A0.

Bind this entry and its imported ``fixed_goal_bootstrap.py`` in the new
workorder's source manifest. The original fixed entry keeps exact goals.
An opted-in goal may include, for example:

    "endpoint_tolerance": {
      "max_displacement_m": 0.10,
      "region_bounds": [-1.20, 0.02, -1.02, 0.20]
    }

Alternatively, ``"endpoint_zone": [xmin, ymin, xmax, ymax]`` defines a fixed
destination sector with each side at most 2.0 m. A legal nominal endpoint
is used exactly. Otherwise the closest admissible observed free center in
the zone is selected, including when the nominal point is outside the map,
occupied, or blocked by a peer. Each center passes the original endpoint
gate. The two opt-ins are mutually exclusive.

Bounds use [xmin, ymin, xmax, ymax] in merge_map. They describe one fixed
staging or resource region, contain the nominal endpoint, and must stay
strictly inside or disjoint from each declared resource. Supply the same
opt-ins and bounds in paired workorders. The maximum tolerance radius is
0.12 m. Tolerance applies only to a nominal endpoint in an observed grid's
unknown cell with a passing peer endpoint check. With either opt-in, if no
admissible alternative is available, the native allocator handles the
nominal endpoint. Goals without an opt-in go directly to the native allocator.

``exp02_region_endpoint_resolution`` joins the nominal goal ID to the
selected endpoint, allocator reservation and original Nav2 action journal.
The native action can still reject or abort a reserved endpoint.
"""

from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path

if __package__:
    from . import fixed_goal_bootstrap as fixed
else:
    import fixed_goal_bootstrap as fixed


MAX_DISPLACEMENT_M = .12
MAX_ZONE_SIDE_M = 2.0


@dataclass(frozen=True)
class Region:
    bounds: tuple
    radius: float | None = None


def contains(bounds, xy):
    xmin, ymin, xmax, ymax = bounds
    return xmin <= xy[0] <= xmax and ymin <= xy[1] <= ymax


def same_resource_partition(region, resource):
    xmin, ymin, xmax, ymax = region
    left, bottom, right, top = resource
    return (xmax < left or right < xmin or ymax < bottom or top < ymin
            or (left < xmin and bottom < ymin and xmax < right and ymax < top))


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def checked_bounds(bounds):
    if (not isinstance(bounds, list) or len(bounds) != 4 or not all(map(finite_number, bounds))
            or not (bounds[0] < bounds[2] and bounds[1] < bounds[3])):
        raise ValueError('Region and resource bounds must be finite [xmin, ymin, xmax, ymax] rectangles')
    return tuple(bounds)


def load_regions(spec):
    rows = [(row.get('goal_id', str(index)), row) for index, row in enumerate(spec.get('goals', []), 1)
            if 'endpoint_tolerance' in row or 'endpoint_zone' in row]
    if not rows:
        return {}
    if spec.get('frame_id', 'merge_map') != 'merge_map' or not isinstance(spec.get('resources'), list):
        raise ValueError('Endpoint selection requires merge_map and an explicit resources list (possibly empty)')
    resources = [(entry['id'], checked_bounds(entry['bounds'])) for entry in spec['resources']]
    regions = {}
    for goal_id, row in rows:
        radius = None
        if 'endpoint_zone' in row:
            if 'endpoint_tolerance' in row:
                raise ValueError(f'Goal {goal_id} cannot combine endpoint_zone and endpoint_tolerance')
            bounds = checked_bounds(row['endpoint_zone'])
            if max(bounds[2]-bounds[0], bounds[3]-bounds[1]) > MAX_ZONE_SIDE_M:
                raise ValueError(f'Goal {goal_id} endpoint_zone sides must be at most {MAX_ZONE_SIDE_M:g} m')
        else:
            option = row['endpoint_tolerance']
            if not isinstance(option, dict) or set(option) != {'max_displacement_m', 'region_bounds'}:
                raise ValueError(f'Goal {goal_id} needs endpoint_tolerance.max_displacement_m and region_bounds')
            radius = option['max_displacement_m']
            bounds = checked_bounds(option['region_bounds'])
            if not finite_number(radius) or not 0 < radius <= MAX_DISPLACEMENT_M:
                raise ValueError(f'Goal {goal_id} radius must be in (0, {MAX_DISPLACEMENT_M}] m')
        if not contains(bounds, (row['x'], row['y'])):
            raise ValueError(f'Goal {goal_id} nominal endpoint is outside its declared region')
        for name, resource in resources:
            if not same_resource_partition(bounds, resource):
                raise ValueError(f'Goal {goal_id} region touches or crosses resource {name}')
        regions[goal_id] = Region(bounds, radius)
    return regions


def free_centers(grid, evidence, local_xy, nominal, rotation, region, *, own):
    """Scan centers in the bounded window, including on a rotated own grid."""
    ox, oy = evidence['origin_xy']
    res, width, height = evidence['resolution_m'], evidence['width'], evidence['height']
    yaw = evidence['origin_yaw_rad'] if own else 0.
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = local_xy
    _, _, z, w = rotation
    tc, ts = 1-2*z*z, 2*w*z

    def grid_xy(x, y):
        dx, dy = x-ox, y-oy
        return (c*dx + s*dy)/res, (-s*dx + c*dy)/res

    if region.radius is None:
        xmin, ymin, xmax, ymax = region.bounds
        corners = []
        for x, y in ((xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)):
            dx, dy = x-nominal[0], y-nominal[1]
            corners.append(grid_xy(lx + tc*dx - ts*dy, ly + ts*dx + tc*dy))
        cols, rows = zip(*corners)
    else:
        gx, gy = grid_xy(lx, ly)
        reach = region.radius/res
        cols, rows = (gx-reach, gx+reach), (gy-reach, gy+reach)

    for row in range(max(0, math.floor(min(rows))), min(height, math.floor(max(rows))+1)):
        for col in range(max(0, math.floor(min(cols))), min(width, math.floor(max(cols))+1)):
            if grid.data[row*width+col] != 0:
                continue
            px, py = (col+.5)*res, (row+.5)*res
            x, y = ox + c*px - s*py, oy + s*px + c*py
            dx, dy = x-lx, y-ly
            target = (nominal[0] + tc*dx + ts*dy, nominal[1] - ts*dx + tc*dy)
            distance = math.dist(nominal, target)
            if (region.radius is None or distance <= region.radius) and contains(region.bounds, target):
                yield distance, row, col, target, (x, y)


def resolve_endpoint(node, goal, region):
    from nav2_goal_guard import costmap_floor_cell

    nominal, robot = goal.target, goal.robot
    zone = region.radius is None
    evidence = fixed.rejected_endpoint_evidence(node, goal)
    own = not node.shared_navigation_map_active
    own_grid = node.local_maps.get(robot)
    grid = own_grid if own else node.shared_navigation_maps.get(robot)
    source = evidence['own_grid' if own else 'shared_grid']
    own_source = evidence['own_grid']
    peer = evidence['peer_endpoint']
    rotation = evidence['merge_map_to_local_quaternion_xyzw']
    local_xyz = evidence['local_xyz']
    nominal_cell = source.get('own_aligned_cell' if own else 'costmap_floor_cell') if source else None
    own_floor = own_source.get('costmap_floor_cell') if own_source else None
    details = dict(nominal_target=nominal, region_bounds=region.bounds, max_displacement_m=region.radius,
                   endpoint_method='endpoint_zone' if zone else 'endpoint_tolerance',
                   map_phase='own_slam' if own else 'shared_navigation',
                   nominal_local_xyz=local_xyz, alignment_quaternion_xyzw=rotation,
                   alignment_error=evidence['alignment_error'], peer_endpoint=peer,
                   source_grid={key: value for key, value in source.items()
                                if key != 'nearby_free_cells'} if source else None,
                   own_grid_stamp=own_source['stamp'] if own_source else None,
                   nominal_cell=nominal_cell, nominal_own_floor_cell=own_floor)

    def retain(reason):
        return goal, dict(details, resolution=reason, selected_cell=None)

    local_goal_valid = node.allocator.local_goal_valid
    if zone and local_goal_valid(robot, *nominal):
        return retain('nominal_already_legal')
    if zone and not peer['fresh']:
        return retain('peer_state_not_fresh')
    if not zone and not peer['allowed']:
        return retain('nominal_peer_denied')
    if source is None or own_source is None or (not own and not source['fresh_for_goal_guard']):
        return retain('navigation_grid_missing_or_stale')
    if local_xyz is None or rotation is None or any(abs(component) > 1e-8 for component in rotation[:2]):
        return retain('planar_alignment_unavailable')
    if not zone:
        if not nominal_cell or nominal_cell['value'] != -1 or own_floor['value'] == 100:
            return retain('nominal_not_adjustable_unknown_cell')
        if local_goal_valid(robot, *nominal):
            return retain('nominal_already_legal')

    centers = free_centers(grid, source, local_xyz[:2], nominal, rotation, region, own=own)
    for distance, row, col, target, local_xy in sorted(centers):
        # The native own-grid occupied veto also applies in shared mode. Skip
        # those probes before calling the original stateful assignment check.
        if costmap_floor_cell(own_grid, *local_xy) == 100 or not local_goal_valid(robot, *target):
            continue
        return replace(goal, target=target), dict(details, resolution='region_cell_selected',
                     selected_cell=dict(row=row, col=col, value=0, local_xy=local_xy,
                                        displacement_m=distance))
    return retain('no_legal_region_cell')


class RegionDispatch(fixed.FixedDispatch):
    def __init__(self, node, startup, goals, record, regions):
        super().__init__(node, startup, goals, record)
        self.regions = regions

    def apply(self, goals):
        selected = []
        resolutions = []
        for goal in goals:
            region = self.regions.get(goal.goal_id)
            if region is None:
                selected.append(goal)
                continue
            target, evidence = resolve_endpoint(self.node, goal, region)
            selected.append(target)
            resolutions.append((target, evidence))
        proposals, rejected, action = super().apply(tuple(selected))
        for goal, evidence in resolutions:
            reservation = proposals.get(goal.robot)
            self.record('exp02_region_endpoint_resolution', robot=goal.robot, goal_id=goal.goal_id,
                        release_g=goal.release_ns / fixed.NS,
                        planned_g=(self.startup.next_slot-self.period_ns) / fixed.NS,
                        decision_id=action.decision_id, map_version=action.map_version,
                        selected_target=goal.target, actual_target=reservation[0] if reservation else None,
                        selection_displacement_m=math.dist(evidence['nominal_target'], goal.target),
                        token=reservation[1] if reservation else None,
                        allocator_rejection=rejected.get(goal.robot), **evidence)
        return proposals, rejected, action


def main():
    regions = load_regions(json.loads(Path(os.environ['EXP02_WORKORDER']).read_text()))
    if not regions:
        return fixed.main()

    original_dispatch = fixed.FixedDispatch
    # Only this process installs the research dispatch factory. Leave the
    # frozen entry, startup gate, engine and action clients untouched.
    fixed.FixedDispatch = lambda node, startup, goals, record: RegionDispatch(
        node, startup, goals, record, regions)
    try:
        return fixed.main()
    finally:
        fixed.FixedDispatch = original_dispatch


if __name__ == '__main__':
    main()
