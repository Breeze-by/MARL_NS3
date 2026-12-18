"""EXP-08 §4.1 receipt replay. No live ROS, world geometry or robot commands.

Run from the physical project root with
bash net01/ros-python.sh -m tools.exp08.experiment_replay.
"""
from collections import Counter
import json
from pathlib import Path
import sys

from diagnose import observed_row
from candidate_clearance import candidate_costmap_scope
from tools.exp03.exploration_shadow import observe_routes
from tools.exp04 import replay, adapter
from tools.exp05 import audit
from tools.tb_compare import audit as history


ARCHIVE = Path('local-runs/tbfinal16')
CASES = ('r1f1a1', 'd3f1a1', 'd3f1a2', 'h1f1a2')


def verify_decisions(case, capture=False):
    """Recover F1 on original lattice, including original costmap seed receipts."""
    history.check_exit(case)
    ready = history.read(case.parent/'ready'/f'{case.name}.json')
    variant, session, events = history.receipts(case, ready)
    config = ready['exp05_maps']
    if config['frontier_variant'] != 'F1' or config['coordination_variant'] != 'C0':
        raise ValueError(f'{case}: not a historical F1 C0 arm')
    totals = Counter()
    for snap, logged in zip(replay.iter_snapshots(case), events['reference'], strict=True):
        allocator = snap.allocator()
        adapter.install_allocator(type(allocator), 'F1')
        if capture:
            with candidate_costmap_scope(.25):
                seen, routes = observe_routes(allocator, capture_local_routes=True)
            obs = dict(seen, joint_assignment_rule='maximum-participation-v1')
        else:
            obs = replay.observe(allocator)
        d = snap.decision
        expected = d['observed_state_and_candidates']
        actual = observed_row(obs)
        diff = [k for k in expected.keys() | actual.keys()
                if k not in expected or k not in actual or expected[k] != actual[k]]
        if diff:
            raise ValueError((case.name, d['decision_id'], 'observation', diff))
        route_checks = [(x['robot'], x['target'], x['separation_by_peer_m'], x['admitted'])
                        for x in snap.events['active_route_guard_candidate']]
        if allocator.route_checks != route_checks:
            raise ValueError((case.name, d['decision_id'], 'active route admission'))
        joint, = snap.events['rl_joint_action']
        if capture:
            selected = {r['id']: routes[c] for r,c in zip(actual['robots'], d['choices'])
                        if c >= 0}
            witness = dict(case=case.name, decision_id=d['decision_id'], map_version=obs['map_version'],
                           sim=obs['sim_stamp'], robots=actual['robots'], selected=selected,
                           active=snap.paths, choices=d['choices'])
            print(json.dumps(witness, allow_nan=False), flush=True)
            continue
        # Re-solve A1/A2, check the original mask, encoded 701-vector, slots and C0 action.
        audit.verify(case, d, logged, joint, expected, variant)
        totals.update(decisions=1, selected=sum(c >= 0 for c in d['choices']),
                      keep=d['choices'].count(-1), wait=d['choices'].count(-2),
                      candidates=len(obs['candidates']), shared=int(snap.shared),
                      route_checks=len(route_checks), route_vetoes=sum(not x[-1] for x in route_checks),
                      raw_conflict_pairs=len(logged['raw_conflicts']))
    return dict(case=str(case), session=session, arm='F1'+variant+'C0', **totals)


if __name__ == '__main__':
    capture = '--routes' in sys.argv
    for name in [x for x in sys.argv[1:] if x != '--routes'] or CASES:
        result = verify_decisions(ARCHIVE/name,capture)
        if not capture:
            print(json.dumps(result), flush=True)
