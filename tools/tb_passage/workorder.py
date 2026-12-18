"""Shared Waffle fixed tasks. Only solver-derived resource visits determine lease order."""
from dataclasses import asdict
from itertools import groupby
import json
from pathlib import Path

from tools.exp03.cbs import conflict_based_search
from tools.exp03.intersection_workorder import build as intersection
from tools.exp03.planning import cooperative_astar
from tools.exp03.resource_leasing import FRAME, PROFILE, load_profile

SOURCE = Path(__file__).resolve().parents[2]/'local-runs/e03c1'
FIXTURES = {'S01':'i2', 'S02':'n2'}


def bay_visits(order, paths):
    """Attach fixed legs to every visit of the corridor, in discrete entry order."""
    resource, = order['resources']
    left, bottom, right, top = resource['bounds']

    def vertex(goal):
        x, y = goal['x'], goal['y']
        if x < left:
            return 'west'
        if x > right:
            return 'east'
        if y > top:
            return 'bay'
        if y >= bottom:
            return resource['id']
        raise ValueError('Goal outside the registered S02 graph')

    visits = []
    for robot, path in paths.items():
        legs = [(vertex(g), str(i)) for i,g in enumerate(order['goals'],1) if g['robot'] == robot]
        # Consecutive in-lane goals are one reservation, ending with the exit leg.
        groups = [(v,[goal for _,goal in group]) for v,group in groupby(legs, key=lambda x:x[0])]
        moves = [(t,v) for t,v in enumerate(path) if t and v != path[t-1]]
        if [v for _,v in moves] != [v for v,_ in groups]:
            raise ValueError(f'{robot}: discrete path does not realize the fixed waypoint sequence')
        for i,(step,v) in enumerate(moves):
            if v == resource['id']:
                visits.append(dict(resource=v, step=step, robot=robot, goal_ids=groups[i][1]+groups[i+1][1]))
    return sorted(visits, key=lambda row:row['step'])


def passing_bay(order, variant):
    """Two interacting vehicles. The third vehicle parks outside the corridor."""
    graph = {'west_start':['west'], 'west':['west_start','counterflow'],
             'counterflow':['west','bay','east'], 'bay':['counterflow'], 'east':['counterflow']}
    tasks = {'tb1':('west_start','east'), 'tb2':('east','west')}
    if variant == 'C1':
        algorithm, success = 'fixed-priority-cooperative-astar', 'solved'
        limits = dict(priority=list(tasks), horizon=8, max_expansions=100)
        plan = cooperative_astar(graph, tasks, **limits)
    else:
        algorithm, success = 'conflict-based-search', 'optimal_within_horizon'
        limits = dict(horizon=8, max_high_level_expansions=100, max_low_level_expansions=1000)
        plan = conflict_based_search(graph, tasks, **limits)
    if plan.reason != success:
        raise RuntimeError(f'{variant} S02 failed: {plan.reason}')
    visits = bay_visits(order, plan.paths)
    order['exp03_discrete_plan'] = dict(algorithm=algorithm, graph=graph, tasks=tasks, limits=limits,
                                        resource_visits=visits, **asdict(plan))
    resource, = order['resources']
    spec = dict(bounds=resource['bounds'], goal_chains=[v['goal_ids'] for v in visits])
    order['resource_leasing'] = dict(version=PROFILE, frame=FRAME, resources={resource['id']:spec})


def build(scenario, variant):
    if variant not in ('NR','C1','C2'):
        raise ValueError(f'Unknown fixed-task variant: {variant}')
    source = json.loads((SOURCE/'workorders'/f'{FIXTURES[scenario]}.json').read_text())
    # Reuse only the workload and original static geometry. The earlier n2
    # witness times predate its release change, and its queue was prescribed.
    order = {k:source[k] for k in ('frame_id','start_g','end_g','task_source','resources','goals',
                                   'injections','c0_feasibility','endpoint_contract')}
    order.update(scenario_id=f'{scenario}-fixed-passage', mode='fixed',
                 scope='Waffle fixed NavigateToPose tasks with common release times and endpoint zones',
                 geometry_witness=[dict(robot=w['robot'], static_waypoints=w['static_waypoints'],
                                        release_g=g['release_g'])
                                   for w,g in zip(source['geometry_witness'],order['goals'],strict=True)])
    if variant == 'NR':
        return order
    if scenario == 'S01':
        intersection(order, variant)
        plan = order['exp03_discrete_plan']
        queue = order['resource_leasing']['resources']['intersection']['goal_ids']
        plan['resource_visits'] = [
            dict(resource='intersection', step=plan['paths'][goal_id].index('intersection'),
                 robot=order['goals'][int(goal_id)-1]['robot'], goal_ids=[goal_id]) for goal_id in queue]
    else:
        passing_bay(order, variant)
    load_profile(order)
    # Session gates and post-exit checks compare the actual JSON representation.
    return json.loads(json.dumps(order, allow_nan=False))
