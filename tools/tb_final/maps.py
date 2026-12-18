"""Waffle holdout geometry. Only the offline fixture builder reads the full world."""
from itertools import combinations
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from tools.exp06 import fixtures

ROOT = fixtures.ROOT

# Two office cores. The outside routes are 2.00 m wide, the middle one 2.10 m.
# Long walls have offset 1.90 m doorways, one per room.
OFFICE = [
    (-3.625, -3.425, -.325, -3.275), (-3.625, 2.975, -.325, 3.125),
    (-3.625, -.225, -.325, -.075),
    (-3.625, -3.275, -3.475, .500), (-3.625, 2.400, -3.475, 2.975),
    (-.475, -3.275, -.325, -2.900), (-.475, -1.000, -.325, 2.975),
    (1.775, -3.425, 5.075, -3.275), (1.775, 2.975, 5.075, 3.125),
    (1.775, -.225, 5.075, -.075),
    (1.775, -3.275, 1.925, .800), (1.775, 2.700, 1.925, 2.975),
    (4.925, -3.275, 5.075, -2.550), (4.925, -.650, 5.075, 2.975),
]

# Three double racks with staggered 1.90 m cross aisles. The long aisles are
# 2.10–2.15 m wide. The end aisles are both 1.90 m wide.
SHELVES = [
    (-3.525, -3.525, -2.175, -2.125), (-3.525, -.225, -2.175, 3.225),
    (-.025, -3.525, 1.375, .225), (-.025, 2.125, 1.375, 3.225),
    (3.525, -3.525, 4.975, -1.725), (3.525, .175, 4.975, 3.225),
]

NEW = {
    'd': ('office-loops-v1', 2026121601, OFFICE,
          [(-1.475, -4.475), (.725, -4.275), (2.925, -4.475)]),
    's': ('staggered-shelves-v1', 2026121602, SHELVES,
          [(-4.575, 2.025), (-1.125, -2.625), (6.025, 2.925)]),
}


def export(key):
    family, seed, boxes, xy = NEW[key]
    world = ROOT / 'inputs/worlds/tb-final' / f'{family}.sdf'
    path = ROOT / 'inputs/scenes/tb-final' / f'{family}.json'
    with TemporaryDirectory() as tmp:
        sdf = Path(tmp) / world.name
        fixtures.write_sdf(sdf, family.replace('-', '_'), seed, fixtures.OUTER + boxes)
        ref, touched = fixtures.load_reference(sdf, ROOT/'assets/gazebo_models', xy)
        scene = dict(id='tb-final-'+family, category=family, split='TB_FINAL_NEW_LAYOUT',
                     world_relative_phase=world.relative_to(ROOT).as_posix(),
                     world_sha256=fixtures.sha(sdf),
                     source_provenance=dict(generator='workspace/rl02/maps.py::write_sdf',
                                            layout_source='tools/tb_final/maps.py', layout_id=key),
                     physics_seed=seed, robots=[dict(name=n,x=x,y=y,yaw=0.)
                                                for n,(x,y) in zip(fixtures.ROBOTS,xy)],
                     wheel_contact_slip=1e-5, ode_solver_type='quick', rotation_shim=False,
                     peer_timing=False, maximum_autonomy_sim_s=120, maximum_decisions=23,
                     reference_bounds=ref.bounds, reference_boundary_connections=touched,
                     reference_area_m2=int(ref.reference_free.sum())*ref.resolution**2,
                     spawn_clearance_m=[float(ref.clearance[ref.cell(p)]) for p in xy],
                     minimum_spawn_pair_m=min(math.dist(a,b) for a,b in combinations(xy,2)))
        fixtures.publish(world, sdf.read_bytes())
        fixtures.publish(path, (json.dumps(scene,indent=2,allow_nan=False)+'\n').encode())


def qualify(key, directory):
    """Apply the original EXP-06 tests and schema in a task-owned directory."""
    extra = {k:ROOT/'inputs/scenes/tb-final'/f'{v[0]}.json' for k,v in NEW.items()}
    with patch.object(fixtures,'FIXTURES',directory), patch.dict(fixtures.ORIGINALS,extra):
        fixtures.qualify(key)


if __name__ == '__main__':
    for name in NEW:
        export(name)
