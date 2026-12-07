"""Apply V4 clearance to nearby parts of routes proposed in the same decision."""

import inspect
import os
import textwrap

from multi_robot_exploration.allocation import route_prefix, route_separation


REVISION = 'room-counterflow-v1'
PREFIX_M = 1.5


def concurrent_conflicts(candidates, prefixes, endpoint_conflicts, clearance):
    conflicts = []
    blocked = set(endpoint_conflicts)
    for i, first in enumerate(candidates):
        first_path = prefixes.get(id(first))
        if first_path is None:
            continue
        for j, second in enumerate(candidates[i + 1:], i + 1):
            second_path = prefixes.get(id(second))
            if second_path is None or first['robot'] == second['robot'] or (i, j) in blocked:
                continue
            distance = route_separation(first_path, second_path)
            if distance < clearance:
                conflicts.append(dict(indices=(i, j), robots=(first['robot'], second['robot']),
                                      targets=(first['position'], second['position']), separation_m=distance))
    return conflicts


def install_allocator(allocator_class):
    """Add route collection in the optional HQ, preserving the bound V4 source."""
    original = allocator_class.get_observation
    source = textwrap.dedent(inspect.getsource(original))
    anchors = (
        ("    candidates, robot_rows, masks = [], [], []\n",
         """    candidates, robot_rows, masks = [], [], []
    coordinating = (self.room_coordination_active()
                    and sum(robot.state == 'idle' for robot in self.robots.values()) >= 2)
    coordination_prefixes = {}
"""),
        ("            if initial_routes or check_active_route:\n",
         """            if initial_routes or check_active_route or (coordinating and robot.state == 'idle'):
"""),
        ("        if local_data is not None and check_active_route:\n",
         """        coordinate_robot = coordinating and robot.state == 'idle'
        if local_data is not None and (check_active_route or coordinate_robot):
"""),
        ("                if not active_route_guard(candidate, route):\n"
         "                    candidate['valid'] = candidate['traditional_eligible'] = False\n",
         """                if check_active_route and not active_route_guard(candidate, route):
                    candidate['valid'] = candidate['traditional_eligible'] = False
                elif coordinate_robot:
                    coordination_prefixes[id(candidate)] = route_prefix(route, PREFIX_M)
"""),
        ("    contract={'legacy':CONTRACT,",
         """    simultaneous = concurrent_conflicts(candidates, coordination_prefixes, endpoint_conflicts,
                                       self.initial_route_conflicts[1]) if coordinating else []
    if simultaneous:
        self.event('room_counterflow_conflicts', revision=REVISION, decision_id=self.decision_id,
                   prefix_m=PREFIX_M, separation_m=self.initial_route_conflicts[1], pairs=simultaneous)
        route_conflicts = (*route_conflicts, *(pair['indices'] for pair in simultaneous))
    contract={'legacy':CONTRACT,"""),
    )
    for anchor, replacement in anchors:
        if source.count(anchor) != 1:
            raise RuntimeError('Original V4 Allocator observation source no longer matches the reviewed seams')
        source = source.replace(anchor, replacement, 1)
    namespace = dict(original.__globals__, concurrent_conflicts=concurrent_conflicts,
                     REVISION=REVISION, PREFIX_M=PREFIX_M)
    exec(compile(source, __file__, 'exec'), namespace)
    allocator_class.get_observation = namespace['get_observation']


def attach(node):
    allocator = node.allocator
    if allocator.candidate_mode != 'rl04_approach_v2' or allocator.initial_route_conflicts is None:
        raise RuntimeError('Concurrent route coordination requires V4 local route and peer clearance')
    allocator.room_coordination_active = lambda: node.shared_navigation_map_active
    node.record(dict(kind='room_counterflow_applied', revision=REVISION, sim=node.now(), pid=os.getpid(),
                     prefix_m=PREFIX_M, separation_m=allocator.initial_route_conflicts[1],
                     initial_route_rule='original V4 before shared activation',
                     active_route_rule='original V4 once a peer goal is owned'))
