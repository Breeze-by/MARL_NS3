"""Post-stop only. ./ros.sh python3 -m nav.fleet_map_score /media/nav/fleet-explore.<run>"""
import json
from pathlib import Path
import sys
import tempfile
from xml.etree import ElementTree as ET

from nav.fleet_frontier import merge
from tools.analyze_t95_views import load_reference, measure
from workspace.gz01.metrics import sample_received


def reference(scene):
    """Normalize SDF names for ProjectedWorld, retaining the exact static collision geometry."""
    tree = ET.parse(scene)
    world = tree.find('world')
    starts = []
    for i in (1,2,3):
        robot = world.find(f"model[@name='tb{i}']")
        starts.append(tuple(map(float,robot.findtext('pose').split()[:2])))
        world.remove(robot)
    world.find("model[@name='floor']").set('name','my_floor')
    if world.find('state') is None:
        ET.SubElement(world,'state',world_name=world.get('name'))
    with tempfile.TemporaryDirectory() as temp:
        geometry = Path(temp)/'static.world'
        tree.write(geometry)
        ref,_ = load_reference(geometry,Path('/mnt/assets/gazebo_models'),starts)
    return ref


def score(out):
    out = Path(out)
    exits = json.loads((out/'exit.json').read_text())
    if not {'gazebo','tb1','tb2','tb3'} <= exits.keys():
        raise ValueError('Missing fleet process exit evidence')
    trial = json.loads((out/'trial.json').read_text())
    if trial['mode'] != 'explore':
        raise ValueError('Expected fleet exploration')
    saved = json.loads((out/'received.json').read_text())
    grids = {int(i):m for i,m in saved['grids'].items()}
    starts = {int(i):xy for i,xy in saved['starts'].items()}
    if grids.keys() != starts.keys() or set(grids)!={1,2,3}:
        raise ValueError('Missing one or more received maps or calibrations')
    if len({g['res'] for g in grids.values()})!=1:
        raise ValueError('Fleet grids have different resolutions')
    # Use only the retained central inputs for merging. Preserve actual offsets;
    # neither reference positions nor fitted map corrections enter merge().
    grid,_,origin,res = merge(grids,starts)
    ref = reference(out/'scene.world')
    metrics = measure(sample_received(grid,res,(*origin,0.),ref),ref)
    ages = {i:(trial['end']-m['stamp'])/1e9 for i,m in grids.items()}
    audit = json.loads((out/'audit.json').read_text())
    qualified = metrics['coverage'] if metrics['map_quality_valid'] else None
    covered = qualified is not None and qualified >= .98
    claimed = trial['reason']=='frontiers_exhausted'
    passed = (claimed and covered and audit['passed'] and not any(exits.values())
              and all(0<=age<2 for age in ages.values()))
    return dict(scope='last_received_grids_only', reason=trial['reason'], process_exit=exits,
                fleet_audit_passed=audit['passed'],source_age_s=ages,
                quality_valid_coverage=qualified, meets_98pct=covered,
                unsupported_completion=claimed and not passed, passed=passed, metrics=metrics)


if __name__=='__main__':
    folder = Path(sys.argv[1])
    report = score(folder)
    data = json.dumps(report,indent=2,allow_nan=False)
    (folder/'map_score.json').write_text(data+'\n')
    print(data)
    sys.exit(0 if report['passed'] else 1)
