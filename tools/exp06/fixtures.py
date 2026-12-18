#!/usr/bin/env python3
"""Generate the two EXP-06 holdouts and qualify all eight static inputs offline."""

from itertools import combinations
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from scipy.ndimage import label

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from workspace.rl02.maps import BOTTOM, LEFT, RIGHT, ROI, THICKNESS, TOP, sha, write_sdf
from workspace.gz01.metrics import load_reference
from tools.exp02.scenarios import (
    BODY_BOX_WIDTH, BODY_SWEEP, GOAL_TOLERANCE, GRID, HQ_PEER_RADIUS, LOCALIZATION_XY,
    NAV_PADDING, NAV_RADIUS, PARKED_PEER_MARGIN, ROBOTS, STATIC_MARGIN,
)

FIXTURES = ROOT / 'local-runs/e06maps/fixtures'
ORIGINALS = {
    'z': 'base26-v2/scenes/h01.json',
    'w': 'base26-v2/scenes/h02.json',
    'p': 'base26-v2/scenes/h03.json',
    'o': 'navmaps19/maps/offset-rooms/scene.json',
    'x': 'navmaps19/maps/cross-corridors/scene.json',
    'r': 'ps25/scenes/p04.json',
}
OUTER = [
    (LEFT, BOTTOM, RIGHT, BOTTOM + THICKNESS), (LEFT, TOP - THICKNESS, RIGHT, TOP),
    (LEFT, BOTTOM, LEFT + THICKNESS, TOP), (RIGHT - THICKNESS, BOTTOM, RIGHT, TOP),
]
HOLDOUTS = {
    'h': ('open-hall', 2026124101,
          [(-4.125, -.925), (-3.775, .025), (-4.125, .975)],
          [(-1.15, 1.65, -.45, 2.35), (1.10, -2.75, 1.85, -2.00),
           (3.75, .65, 4.40, 1.30)]),
    'b': ('yield-bottleneck', 2026124102,
          [(-3.775, 2.325), (-3.375, -2.575), (5.325, .025)],
          [(-1.6, BOTTOM, 2.9, -.45), (-1.6, .45, -.25, TOP),
           (1.55, .45, 2.9, TOP), (-.25, 2.25, 1.55, TOP)]),
}


def publish(path, data):
    """Never overwrite a fixture that could already be bound in a work order."""
    if path.exists():
        if path.read_bytes() != data:
            raise ValueError(f'Existing fixture differs: {path}')
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('xb') as stream:
        stream.write(data)


def holdout(key):
    family, seed, starts, boxes = HOLDOUTS[key]
    world = ROOT / f'inputs/worlds/exploration-exp06/{key}.sdf'
    with TemporaryDirectory() as directory:
        sdf = Path(directory) / world.name
        write_sdf(sdf, family, seed, OUTER + boxes)
        publish(world, sdf.read_bytes())
    return dict(
        id='exp06-' + family, split='EXP06_HOLDOUT', category=family,
        world_relative_phase=str(world.relative_to(ROOT)), world_sha256=sha(world),
        source_provenance=dict(generator='workspace/rl02/maps.py::write_sdf',
                               layout_source='tools/exp06/fixtures.py', layout_id=key,
                               interior_collision_boxes_xyxy_m=boxes),
        physics_seed=seed,
        robots=[dict(name=name, x=x, y=y, yaw=0.) for name, (x, y) in zip(ROBOTS, starts)],
        wheel_contact_slip=1e-5, ode_solver_type='quick', rotation_shim=False, peer_timing=False,
        maximum_autonomy_sim_s=120, maximum_decisions=23,
        qualification='Static geometry only. See EXP-06 qualification.json.',
    )


def yield_bay(ref):
    """The bay is clear of the through line even with a parked goal's tolerance."""
    left, right, parked = (-2.475, .025), (3.775, .025), (.625, 1.325)
    row, west = ref.cell(left)
    _, east = ref.cell(right)
    north, bay = ref.cell(parked)
    corridor = float(ref.clearance[row, west:east+1].min())
    approach = float(ref.clearance[row:north+1, bay].min())
    stop = float(ref.clearance[north, bay])
    separation = parked[1] - left[1]
    # Cut only the west throat. The two rooms must then be disconnected.
    split = ref.reference_free.copy()
    split[ref.cell((0., -.45))[0]:ref.cell((0., .45))[0]+1, ref.cell((-.925, 0.))[1]] = False
    components, _ = label(split)
    width = HOLDOUTS['b'][3][1][1] - HOLDOUTS['b'][3][0][3]
    span = width - 2 * (NAV_RADIUS + NAV_PADDING)
    if (components[row, west] == components[row, east] or span >= HQ_PEER_RADIUS
            or min(corridor, approach, stop - GOAL_TOLERANCE) < STATIC_MARGIN
            or separation < PARKED_PEER_MARGIN):
        raise ValueError('Missing required single-lane or parked bypass witness')
    return dict(
        single_lane_basis='Padded Nav2 centres and HQ peer spacing, not bare chassis width.',
        channel_width_m=width, maximum_padded_nav_center_span_m=span,
        west_throat_cut_disconnects_rooms=True, through_line_xy_m=[left, right],
        parked_xy_m=parked, bay_entry_xy_m=[parked[0], left[1]],
        through_min_clearance_m=corridor, bay_approach_min_clearance_m=approach,
        parked_min_clearance_m=stop, parked_to_line_m=separation,
        parked_peer_required_m=PARKED_PEER_MARGIN, parked_xy_tolerance_m=GOAL_TOLERANCE,
        sequence='Enter bay alone. Wait off the through line. Exit after peer clears.',
    )


def qualify(key):
    directory = FIXTURES / key
    if key in ORIGINALS:
        source = ROOT / 'local-runs' / ORIGINALS[key]
        scene = json.loads(source.read_text())
    else:
        source = ROOT / f'inputs/scenes/exploration-exp06/{key}.json'
        scene = holdout(key)
    world = ROOT / scene['world_relative_phase']
    starts = [[r[k] for k in ('x', 'y', 'yaw')] for r in scene['robots']]
    xy = [p[:2] for p in starts]
    ref, touched = load_reference(world, ROOT / 'assets/gazebo_models', xy)
    cells = int(ref.reference_free.sum())
    area = cells * ref.resolution**2
    clearance = [float(ref.clearance[ref.cell(p)]) for p in xy]
    pair = min(math.dist(a, b) for a, b in combinations(xy, 2))
    counts = {str(r): label(ref.reference_free & (ref.clearance >= r))[1]
              for r in (NAV_RADIUS, .30, .38)}
    # Each robot must be able to move at least 0.50 m with the others stationary.
    rows, cols = np.indices(ref.shape)
    distances = [np.hypot(ref.origin[0] + (cols + .5) * GRID - x,
                          ref.origin[1] + (rows + .5) * GRID - y) for x, y in xy]
    escapes = []
    for i, p in enumerate(xy):
        free = ref.reference_free & (ref.clearance >= .38)
        for j, distance in enumerate(distances):
            if i != j:
                free &= distance > HQ_PEER_RADIUS + GRID / math.sqrt(2)
        groups, _ = label(free)
        group = groups[ref.cell(p)]
        escapes.append(float(distances[i][groups == group].max()) if group else 0.)
    if (tuple(r['name'] for r in scene['robots']) != ROBOTS or any(p[2] != 0 for p in starts)
            or scene['wheel_contact_slip'] != 1e-5 or scene['ode_solver_type'] != 'quick'
            or scene['world_sha256'] != sha(world) or ref.resolution != GRID
            or not np.allclose(ref.bounds, ROI, atol=1e-10, rtol=0)
            or set(counts.values()) != {1} or min(clearance) < .40
            or pair < .75 or min(escapes) < .50):
        raise ValueError(f'{key}: failed static qualification')
    geometry = dict(reference_bounds=ref.bounds, reference_boundary_connections=touched,
                    reference_area_m2=area, spawn_clearance_m=clearance, minimum_spawn_pair_m=pair)
    if key in HOLDOUTS:
        scene.update(geometry)
        publish(source, (json.dumps(scene, indent=2, allow_nan=False) + '\n').encode())
    if (not math.isclose(scene['reference_area_m2'], area, abs_tol=1e-9)
            or scene['reference_boundary_connections'] != touched):
        raise ValueError(f'{key}: reference changed')
    result = dict(
        qualified=True, scope='Static checks only. No claim of dynamic navigation success.',
        source_scene=str(source.relative_to(ROOT)),
        scene_relative_phase=str((directory / 'scene.json').relative_to(ROOT)),
        world_relative_phase=scene['world_relative_phase'], physics_seed=scene['physics_seed'],
        starts=starts, reference_cells=cells, resolution_m=GRID, **geometry,
        connected_components_by_clearance_m=counts,
        main_box_width_m=BODY_BOX_WIDTH, body_sweep_radius_m=BODY_SWEEP,
        nav_radius_m=NAV_RADIUS, nav_padding_m=NAV_PADDING, nav_soft_inflation_radius_m=.55,
        hq_peer_radius_m=HQ_PEER_RADIUS, localization_xy_m=LOCALIZATION_XY,
        static_margin_m=STATIC_MARGIN,
        spawn_wall_margin_after_static_allowance_m=[c - STATIC_MARGIN for c in clearance],
        spawn_pair_margin_after_peer_and_localization_m=pair - HQ_PEER_RADIUS - 2*LOCALIZATION_XY,
        stationary_peers_max_reachable_displacement_at_038_m=escapes,
    )
    if key == 'b':
        result['yield_bay'] = yield_bay(ref)
    publish(directory / 'scene.json', source.read_bytes())
    publish(directory / 'qualification.json', (json.dumps(result, indent=2, allow_nan=False) + '\n').encode())
    print(f'{key} {cells} cells, {area:.4f} m², min wall {min(clearance):.3f}, pair {pair:.3f} m')


if __name__ == '__main__':
    for key in (*ORIGINALS, *HOLDOUTS):
        qualify(key)
