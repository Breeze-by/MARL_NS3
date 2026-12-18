"""EXP-08 fixed pilots, reused EXP-02/03 geometry and separately counted clearances."""
from dataclasses import asdict
import json

from tools.exp03.cbs import conflict_based_search
from tools.exp03.planning import cooperative_astar
from tools.exp03 import recovery_bootstrap as recovery, recovery_fault_bootstrap as fault
from tools.tb_passage import workorder as passage


FIXTURES = dict(passage.FIXTURES, S07='d5')
BLOCKS = (
    ('S01', 'i1', 347520908, 818420037, 'nab'),
    ('S02', 'n1', 131258520, 1961763301, 'ban'),
    ('S07', 'd1', 1029856643, 818420037, 'ab'),
)


def schedule(task, session_base):
    slots = []
    for scenario, block, seed, native, order in BLOCKS:
        for code in order:
            j = len(slots) + 1
            slots.append(dict(index=j, block=block, identity=block+code, scenario=scenario,
                              variant={'n':'NR', 'a':'C1', 'b':'C2'}[code], session=session_base+j,
                              physics_seed=seed, network_seed=native))
    return dict(task=task.name, window_g=[20,140], slots=slots)


def delay_order(variant):
    """S07 fixes the crossing releases at G55/G65, unlike S01's simultaneous pair.

    Model the two unavailable slots as a private directed prefix on the south
    approach for both solvers. Only the gate sequence is used for execution.
    """
    source = json.loads((passage.SOURCE/'workorders/d5.json').read_text())
    order = {k:source[k] for k in ('frame_id','start_g','end_g','task_source','resources','injections',
                                    'c0_feasibility','geometry_witness','motion_holds','endpoint_contract')}
    order.update(scenario_id='S07-fixed-recovery', mode='fixed', goals=source['goals'][:5])
    west, south = order['goals'][3:5]
    if (west['release_g'],south['release_g']) != (55,65):
        raise ValueError('The original S07 G55/G65 releases changed')
    graph = dict(west=['intersection'], south_G55=['south_G60'], south_G60=['south'],
                 south=['intersection'], intersection=['east','north'], east=[], north=[])
    tasks = {'4':('west','east'), '5':('south_G55','north')}
    if variant == 'C1':
        algorithm = 'fixed-priority-cooperative-astar'
        limits = dict(priority=list(tasks), horizon=8, max_expansions=100)
        solution = cooperative_astar(graph,tasks,**limits)
    elif variant == 'C2':
        algorithm = 'conflict-based-search'
        limits = dict(horizon=8, max_high_level_expansions=100, max_low_level_expansions=1000)
        solution = conflict_based_search(graph,tasks,**limits)
    else:
        raise ValueError('Only the two reservation arms receive S07')
    if solution.reason not in ('solved','optimal_within_horizon'):
        raise RuntimeError(solution.reason)
    rid = 'intersection'
    visits = sorted([dict(resource=rid, step=path.index(rid), robot=order['goals'][int(g)-1]['robot'],
                          goal_ids=[g]) for g,path in solution.paths.items()],key=lambda v:v['step'])
    queue = [v['goal_ids'][0] for v in visits]
    if queue[0] != order['motion_holds']['holds'][0]['goal_id']:
        raise ValueError('First actual holder would differ from the S07 intervention')
    order['exp03_discrete_plan'] = dict(algorithm=algorithm, graph=graph, tasks=tasks,
                                         limits=limits, resource_visits=visits, **asdict(solution))
    order['resource_leasing'] = dict(version=passage.PROFILE, frame=passage.FRAME,
        resources={rid:dict(bounds=order['resources'][0]['bounds'], goal_ids=queue)})
    order['exp08_clearance'] = dict(goal=source['goals'][5], policy=source['resource_recovery'],
                                   fault=source['resource_recovery_fault'])
    return order


def with_clearance(order):
    """Expose the optional action to the original profile and action readers."""
    extra = order.get('exp08_clearance')
    if extra is None:
        return order
    expanded = dict(order, goals=[*order['goals'],extra['goal']], resource_recovery=extra['policy'])
    if 'fault' in extra:
        expanded['resource_recovery_fault'] = extra['fault']
    return expanded


def build(scenario, variant):
    order = delay_order(variant) if scenario == 'S07' else passage.build(scenario,variant)
    if scenario == 'S02' and variant != 'NR':
        # Keep the original nine goals, including 6 at (2.32, .08). Only a
        # verified terminal with continued occupancy can add the east leg.
        order['exp08_clearance'] = dict(
            goal=dict(goal_id='10', robot='tb1', x=2.42, y=0., yaw=0., release_g=85,
                      endpoint_zone=[2.36,-.05,2.48,.05]),
            policy=dict(version=recovery.VERSION, resource='counterflow', after_goal_id='6',
                        goal_id='10', deadline_g=105))
    order = json.loads(json.dumps(order,allow_nan=False))
    if 'exp08_clearance' in order:
        (fault if scenario == 'S07' else recovery).load_profile(with_clearance(order))
    return order
