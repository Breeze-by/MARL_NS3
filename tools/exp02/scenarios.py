#!/usr/bin/env python3
"""Author static EXP-02 workorders. This entry point never launches a simulator."""

import argparse
from dataclasses import dataclass, replace
from hashlib import sha256
from itertools import combinations, pairwise
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from workspace.rl02.maps import write_sdf
from workspace.gz01.metrics import load_reference

ROBOTS = ("tb1", "tb2", "tb3")
START_G = 20
END_G = 140
GRID = .05
LOCALIZATION_XY = .05
BODY_SWEEP = .237
BODY_LATERAL_AT_YAW_ZERO = .1531
BODY_BOX_WIDTH = .265
NAV_RADIUS = .25
NAV_PADDING = .01
STATIC_MARGIN = NAV_RADIUS + NAV_PADDING + GRID / math.sqrt(2) + LOCALIZATION_XY
HQ_PEER_RADIUS = .55
GOAL_TOLERANCE = .25
PARKED_PEER_MARGIN = HQ_PEER_RADIUS + 2 * LOCALIZATION_XY + GOAL_TOLERANCE
LASER_X = -.064
MAX_SPEED = .26
WALL = .20

Point = tuple[float, float]
Rect = tuple[float, float, float, float]


@dataclass(frozen=True)
class Move:
    robot: str
    release_g: int
    route: tuple[Point, ...]
    endpoint_zone: Rect | None = None
    scan_from_room: str | None = None


@dataclass(frozen=True)
class Case:
    layout: str
    free: tuple[Rect, ...]
    starts: tuple[Point, ...]
    resources: dict[str, Rect]
    moves: tuple[Move, ...]
    expected: str
    serial_witness: bool = False
    physical_negative: bool = False
    policy_negative: bool = False
    injections: tuple[dict, ...] = ()
    check_staged_scan_returns: bool = False
    goal_regions: tuple[dict, ...] = ()


def move(robot, release_g, *route, endpoint_zone=None, scan_from_room=None):
    return Move(robot, release_g, route, endpoint_zone, scan_from_room)


def fixtures():
    # Rectangles are *open floor*. Their complement is exported as collision boxes.
    cross = ((-2.8, -.65, 2.8, .65), (-.65, -2.8, .65, 2.8),
             (-2.9, 2., -1.1, 3.65))
    cross_starts = ((-1.65, 0.), (0., -1.65), (-2.4, 2.8))
    crossing = {"intersection": (-.65, -.65, .65, .65)}
    garage_cross = move("tb3", 25, (-1.6, 2.8))

    def intersection(release_g, expected):
        return Case("intersection", cross, cross_starts, crossing, (
            move("tb1", 25, (1.65, 0.)), move("tb2", release_g, (0., 1.65)), garage_cross,
        ), expected, serial_witness=release_g > 25)

    def staged_intersection(release_g, expected):
        free = ((-2.50, -.65, 2.50, .65), (-.65, -2.50, .65, 2.50),
                (-.90, -.90, .90, .90), cross[-1])
        starts = ((-2.08, .072), (-.072, -1.86), cross_starts[-1])
        return Case("intersection-staged-v2", free, starts,
                    {"intersection": (-.30, -.30, .30, .30)}, (
                        move("tb1", 25, (-1.11, .11)), move("tb2", 25, (-.11, -.89)), garage_cross,
                        move("tb1", 55, (.86, .11)), move("tb2", release_g, (-.11, .86)),
                    ), expected, serial_witness=release_g > 55)

    garage = (-2.85, .75, -.9, 2.4)
    bay = (.12, .40, 1.68, 1.95)
    strip = (-2.90, -.45, 2.90, .45)
    narrow = (strip, bay, garage)
    counter_starts = ((-1.35, 0.), (.90, 0.), (-2.35, 1.575))
    throat = {"counterflow": (-1.00, -.45, 1.74, .45)}
    garage_counter = move("tb3", 25, (-1.40, 1.575))
    opposing = (move("tb1", 25, (2.32, 0.)), move("tb2", 25, (-1.90, 0.)), garage_counter)
    retreat = (
        move("tb2", 25, (.90, 1.25)), garage_counter,
        move("tb1", 44, (2.32, 0.)),
        move("tb2", 74, (.90, 0.)),
        move("tb2", 91, (-1.90, 0.)),
    )
    counter_v2_starts = ((-1.57, .022), (1.23, -.035), counter_starts[-1])
    west_intent, east_intent = (.26, .08), (-.69, -.08)
    counter_v2 = Case(
        "bay", narrow, counter_v2_starts, throat,
        (move("tb1", 25, west_intent), move("tb2", 25, east_intent), garage_counter),
        "Simultaneous opposing intents terminate before the initially parked peer.",
        check_staged_scan_returns=True,
    )
    counter_staged_v2 = replace(
        counter_v2,
        moves=(move("tb2", 25, (1.18, 1.28)), garage_counter,
               move("tb1", 45, west_intent), move("tb1", 65, (2.32, .08)),
               move("tb2", 90, (1.18, -.035)), move("tb2", 105, east_intent),
               move("tb2", 125, (-1.90, -.08))),
        expected="Retreat into the bay, advance and clear tb1, then re-enter and complete the staged swap.",
        serial_witness=True,
    )
    counter_v3_starts = ((-2.51, .022), (2.23, -.035), counter_starts[-1])
    west_approach, east_approach = (-1.64, .022), (1.24, -.035)
    counter_v3_approach = (move("tb1", 25, west_approach), move("tb2", 25, east_approach), garage_counter)
    west_region = dict(robot="tb1", release_g=55, max_offset_m=.10, bounds=(.21, -.10, .33, .10))
    east_region = dict(robot="tb2", release_g=55, max_offset_m=.10, bounds=(-.73, -.10, -.64, .10))
    counter_v3 = Case(
        "bay-v3", (strip, (.12, .40, 2.05, 2.15), garage), counter_v3_starts, throat,
        (*counter_v3_approach, move("tb1", 55, west_intent), move("tb2", 55, east_intent)),
        "Pre-map from both ends, then issue the original opposing intents at G55.",
        check_staged_scan_returns=True, goal_regions=(west_region, east_region),
    )
    counter_staged_v3 = replace(
        counter_v3,
        moves=(*counter_v3_approach, move("tb2", 40, (1.24, 1.34)),
               move("tb1", 55, west_intent), move("tb1", 75, (2.32, .08)),
               move("tb2", 95, east_approach), move("tb2", 110, east_intent),
               move("tb2", 125, (-1.90, -.08))),
        expected="Pre-map from both ends, then retreat, clear tb1 east, and complete tb2's west passage.",
        serial_witness=True, goal_regions=(west_region, dict(east_region, release_g=110)),
    )

    rooms = ((-3.25, -2.30, -.10, 2.30), (-.10, -.60, .10, .60),
             (.10, -2.30, 3.25, 2.30))
    door_starts = ((-1.9, 1.10), (-2.55, 0.), (-1.9, -1.10))
    doorway = {"door": (-.55, -.60, .55, .60)}

    def door(release_2, release_3, expected):
        return Case("three-at-door", rooms, door_starts, doorway, (
            move("tb1", 25, (-.65, 0.), (.60, 0.), (1.65, -1.10)),
            move("tb2", release_2, (2.10, 0.)),
            move("tb3", release_3, (-.65, 0.), (.60, 0.), (1.65, 1.10)),
        ), expected, serial_witness=release_2 > 25)

    def prepositioned_door(release_2, release_3, expected):
        preposition = (move("tb1", 25, (-.99, 1.055)), move("tb2", 25, (-1.60, .045)),
                       move("tb3", 25, (-.99, -1.055)))
        crossing_tasks = door(release_2, release_3, expected)
        crossing = (move("tb1", 55, (-.55, 0.), (.60, 0.), (1.65, -1.10)),
                    crossing_tasks.moves[1],
                    move("tb3", release_3, (-.55, 0.), (.60, 0.), (1.65, 1.10)))
        return replace(crossing_tasks, moves=(*preposition, *crossing),
                       serial_witness=release_2 > 55, check_staged_scan_returns=True)

    def two_sided_door(release_2, release_3, expected):
        starts = (*door_starts[:2], (2.30, 1.25))
        prewarm = (move("tb1", 25, (-.99, 1.055)), move("tb2", 25, (-1.60, .045)),
                   move("tb3", 25, (1.25, 1.20)))
        crossing = (
            move("tb1", 55, (-.55, 0.), (.60, 0.), (1.65, -1.35),
                 endpoint_zone=(1.10, -1.80, 2.65, -.70), scan_from_room="tb3"),
            move("tb2", release_2, (.60, 0.), (1.65, .16), (2.45, .52),
                 endpoint_zone=(1.65, .35, 2.70, 1.75), scan_from_room="tb3"),
            move("tb3", release_3, (.55, 0.), (-.60, 0.), (-2.20, 1.28),
                 endpoint_zone=(-2.70, .90, -1.75, 1.75), scan_from_room="tb1"),
        )
        return Case("three-at-door", rooms, starts, doorway, (*prewarm, *crossing), expected,
                    serial_witness=release_2 > 55, check_staged_scan_returns=True)

    cases = {
        "S01-simultaneous": intersection(25, "Crossing route overlap intended; arrival overlap must be measured."),
        "S01-staggered": intersection(53, "Serial crossing witness; verify first robot clears before second enters."),
        "S01-v2-simultaneous": staged_intersection(55, "Short approaches first; equal release at G55 for crossing."),
        "S01-v2-staggered": staged_intersection(80, "Same approaches and goals; tb2 crosses after tb1 has cleared."),
        "S02-counterflow": Case("bay", narrow, counter_starts, throat, opposing,
                                "Opposing fixed goals with a feasible retreat; C0 does not command retreat."),
        "S02-retreat": Case("bay", narrow, counter_starts, throat, retreat,
                            "Scripted bay retreat and staged exchange; verify each terminal pose.", serial_witness=True),
        "S02-v2-simultaneous": counter_v2,
        "S02-v2-staged": counter_staged_v2,
        "S02-v3-simultaneous": counter_v3,
        "S02-v3-staged": counter_staged_v3,
        "S02-no-bay-policy": Case("no-bay-policy", (strip, garage), counter_starts, throat, opposing,
                                  "Bay-only ablation; exchange incompatible with the registered C0 envelope.",
                                  policy_negative=True),
        "S02-no-bay": Case("no-bay-physical", ((-2.90, -.26, 2.90, .26), garage),
                           counter_starts, {"counterflow": (-1., -.26, 1.74, .26)}, opposing,
                           "Physical order reversal impossible; frozen Nav2 may reject either task sooner.",
                           physical_negative=True, policy_negative=True),
        "S03-simultaneous": door(25, 25, "Three requests share one door; evaluate actual admission, sequence and starvation."),
        "S03-staggered": door(53, 81, "Three serial passages with independent waiting and terminal positions."),
        "S03-v2-simultaneous": prepositioned_door(55, 55, "Three observed-room first tasks precede simultaneous door requests."),
        "S03-v2-staggered": prepositioned_door(80, 105, "Same room first tasks and door destinations, spaced by 25 s."),
        "S03-v4-simultaneous": two_sided_door(55, 55, "Both rooms first mapped by moving robots; all three zone requests share one door."),
        "S03-v4-staggered": two_sided_door(80, 105, "Same two-sided prewarm, destination zones and door; one request per slot."),
    }
    cases.update(later_fixtures(cases))
    return cases


def later_fixtures(core):
    starts = ((-.60, 0.), (.20, .45), (.20, -.45))
    spread = Case("dispersal-hall", ((-2.90, -2.40, 2.90, 2.40),), starts,
                  {"start_zone": (-1., -.80, .80, .80)}, (
                      move("tb1", 25, (-1.90, 0.)), move("tb2", 25, (1.55, 1.42)),
                      move("tb3", 25, (1.55, -1.42)),
                  ), "Three clustered first tasks disperse; record each first result and shared map activation.")

    storage = (-2.9, 2.15, -1.10, 3.80)
    lane = (-2.90, -.45, 2.90, .45)
    bypass = ((-2.35, .40, -1.45, 1.90), (-2.35, 1., 2.35, 1.90), (1.45, .40, 2.35, 1.90))
    start_block = ((-1.9, 0.), (.10, 0.), (-2.42, 2.98))
    garage = move("tb3", 25, (-1.60, 2.98))
    blocked = Case("blocker-lane", (lane, storage), start_block,
                   {"blocked_lane": (-.8, -.45, .8, .45)},
                   (move("tb1", 25, (1.90, 0.)), garage),
                   "Parked tb2 blocks the only C0 lane; distinguish plan rejection and internal recovery.")

    ring = ((-2.10, 1.20, 2.10, 2.10), (-2.10, -2.10, 2.10, -1.20),
            (-2.10, -2.10, -1.20, 2.10), (1.20, -2.10, 2.10, 2.10))
    ring_starts = ((-.60, 1.65), (1.65, .60), (.50, -1.65))
    ring_resources = {"north": (-1.20, 1.20, 1.20, 2.10),
                      "east": (1.20, -1.20, 2.10, 1.20),
                      "south": (-1.20, -2.10, 1.20, -1.20),
                      "west": (-2.10, -1.20, -1.20, 1.20)}
    cycle = Case("wait-ring", ring, ring_starts, ring_resources, (
        move("tb1", 25, (1.65, 1.65), ring_starts[1]),
        move("tb2", 25, (1.65, -1.65), ring_starts[2]),
        move("tb3", 25, (-1.65, -1.65), (-1.65, 1.65), ring_starts[0]),
    ), "Intents point at occupied successive slots. Live deadlock requires observed waiting edges; "
       "the ring can also admit a synchronized rotation.")
    release_cycle = replace(cycle, layout="wait-ring-with-bay",
                            free=(*ring, (-.25, -3.58, 1.25, -2.05)),
                            moves=(
                                move("tb3", 25, (.50, -2.92)),
                                move("tb2", 43, (1.65, -1.65)),
                                move("tb1", 64, (1.65, 1.65), ring_starts[1]),
                                move("tb3", 84, ring_starts[2], (-1.65, -1.65), (-1.65, 1.65), ring_starts[0]),
                                move("tb2", 113, ring_starts[2]),
                            ), serial_witness=True,
                            expected="Stage tb3 in bay; release occupied slots in sequence; confirm predecessor progress.")

    staggered = core["S01-staggered"]
    stable_task = replace(core["S01-simultaneous"],
                          moves=(move("tb1", 25, (1.65, 0.)), move("tb2", 60, (0., -2.40)),
                                 move("tb3", 25, (-1.60, 2.80))),
                          expected="Unchanged task and release sequence for the goal-replacement pair.")
    return {
        "S04-clustered": spread,
        "S04-dispersed": replace(spread, starts=((-1.05, 0.), (1.15, .90), (1.15, -.90)),
                                 expected="Same fixed tasks, dispersed starts; compare first successes and motion."),
        "S05-blocked": blocked,
        "S05-bypass": replace(blocked, layout="blocker-bypass", free=(lane, storage, *bypass),
                              moves=(move("tb1", 25, (-1.90, 1.45)), garage,
                                     move("tb1", 44, (1.90, 1.45)), move("tb1", 73, (1.90, 0.))),
                              serial_witness=True, expected="Geometrically viable bypass around parked tb2."),
        "S05-retreat": replace(core["S02-retreat"], expected="Move the parked blocker into the bay before passage."),
        "S06-cycle": cycle,
        "S06-release": release_cycle,
        "S07-no-delay": staggered,
        "S07-delay": replace(staggered, serial_witness=False, injections=(
            dict(kind="hold_active_robot_in_resource", robot="tb1", resource="intersection",
                 arm_g=29, latest_entry_g=42, hold_until_g=62),
        ), expected="Hold first robot after actual entry; second release is still G53. Measure overrun and clearance."),
        "S08-no-change": stable_task,
        "S08-replace": replace(stable_task, injections=(
            dict(kind="replace_active_goal", robot="tb1", release_g=31,
                 x=0., y=1.65, yaw=0., require_cancel_ack=True),
        ), expected="Replace in-flight tb1 goal with northern arm after cancellation acknowledgement."),
        "S09-physical-no-exchange": core["S02-no-bay"],
        "S09-known-feasible": core["S02-retreat"],
        "S09-solver-budget": replace(core["S02-retreat"], injections=(
            dict(kind="offline_solver_budget", expanded_nodes=0),
        ), expected="Same known solution; deliberately exhaust offline solve budget and classify timeout."),
    }


def collision_boxes(free):
    xs = sorted({min(r[0] for r in free) - WALL, max(r[2] for r in free) + WALL,
                 *(r[i] for r in free for i in (0, 2))})
    ys = sorted({min(r[1] for r in free) - WALL, max(r[3] for r in free) + WALL,
                 *(r[i] for r in free for i in (1, 3))})
    return [
        (x0, y0, x1, y1)
        for x0, x1 in pairwise(xs) for y0, y1 in pairwise(ys)
        if not any(a <= (x0+x1)/2 <= c and b <= (y0+y1)/2 <= d for a, b, c, d in free)
    ]


def point_rect_distance(point, rect):
    x, y = point
    a, b, c, d = rect
    return math.hypot(max(a-x, x-c, 0), max(b-y, y-d, 0))


def rect_distance(a, b):
    return math.hypot(max(a[0]-b[2], b[0]-a[2], 0), max(a[1]-b[3], b[1]-a[3], 0))


def point_segment_distance(point, start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    if not (dx or dy):
        return math.dist(point, start)
    t = ((point[0]-start[0])*dx + (point[1]-start[1])*dy) / (dx*dx+dy*dy)
    t = min(1., max(0., t))
    return math.dist(point, (start[0]+t*dx, start[1]+t*dy))


def first_rect_hit(start, end, rect):
    low, high = 0., 1.
    for begin, finish, a, b in zip(start, end, rect[:2], rect[2:]):
        step = finish-begin
        if not step:
            if not a <= begin <= b:
                return None
            continue
        t0, t1 = sorted(((a-begin)/step, (b-begin)/step))
        low, high = max(low, t0), min(high, t1)
        if low > high:
            return None
    return low


def segment_rect_distance(start, end, rect):
    """Euclidean clearance for an entire straight segment, including its ends."""
    if first_rect_hit(start, end, rect) is not None:
        return 0.
    a, b, c, d = rect
    return min(point_rect_distance(start, rect), point_rect_distance(end, rect),
               *(point_segment_distance(corner, start, end)
                 for corner in ((a, b), (a, d), (c, b), (c, d))))


def read_collision_boxes(world_path):
    model = ET.parse(world_path).find("world/model[@name='my_floor']")
    boxes = []
    for link in model.findall("link"):
        x, y, z, *yaw = map(float, link.findtext("pose").split())
        width, height, depth = map(float, link.findtext("collision/geometry/box/size").split())
        visual = link.findtext("visual/geometry/box/size")
        if yaw != [0., 0., 0.] or z != 1.25 or depth != 2.5 or visual != link.findtext("collision/geometry/box/size"):
            raise ValueError("Frozen SDF generator did not produce coincident upright collision and visual boxes")
        boxes.append((x-width/2, y-height/2, x+width/2, y+height/2))
    return boxes


def no_exchange_certificate(case, boxes):
    """Prove order preservation in the two no-bay strips without running ROS."""
    strip, garage = case.free
    expected = collision_boxes(case.free)
    if garage[1] <= strip[3] or len(expected) != len(boxes) or any(
        not math.isclose(a, b, abs_tol=1e-9)
        for declared, exported in zip(expected, boxes) for a, b in zip(declared, exported)
    ):
        raise ValueError("Order proof requires the exported sealed strip and disconnected garage")
    width = strip[3]-strip[1]
    center_span = width-2*(NAV_RADIUS+NAV_PADDING)
    if center_span >= HQ_PEER_RADIUS or (case.physical_negative and width >= 2*BODY_BOX_WIDTH):
        raise ValueError("Strip width cannot certify the requested no-exchange case")
    return dict(
        channel_width_m=round(width, 6), disconnected_garage=True,
        maximum_padded_nav_center_span_m=round(center_span, 6),
        hq_minimum_pair_center_distance_m=HQ_PEER_RADIUS,
        minimum_common_cross_section_for_two_main_boxes_m=2*BODY_BOX_WIDTH,
        physical_order_preserved=case.physical_negative,
    )


def scan_wall_return_margin(start, goal, blockers, boxes):
    """Finite ray fan reaching beyond a goal halo under displaced emitter poses."""
    emitter_shift = LOCALIZATION_XY + abs(LASER_X)
    minimum = math.inf
    for ex in (-emitter_shift, 0., emitter_shift):
        for ey in (-emitter_shift, 0., emitter_shift):
            origin = (start[0]+ex, start[1]+ey)
            for gx in (-GRID, 0., GRID):
                for gy in (-GRID, 0., GRID):
                    target = (goal[0]+gx, goal[1]+gy)
                    bearing = math.atan2(target[1]-origin[1], target[0]-origin[0])
                    for step in (-1, 0, 1):
                        angle = bearing + math.radians(step)
                        end = (origin[0]+10*math.cos(angle), origin[1]+10*math.sin(angle))
                        hits = (first_rect_hit(origin, end, box) for box in boxes)
                        first_hit = min((p*10 for p in hits if p is not None), default=0.)
                        required = math.dist(origin, target) + .15
                        probe = (origin[0]+required*math.cos(angle), origin[1]+required*math.sin(angle))
                        if any(point_segment_distance(peer, origin, probe) <= BODY_SWEEP+LOCALIZATION_XY
                               for peer in blockers):
                            return 0.
                        minimum = min(minimum, first_hit - math.dist(origin, target))
    return minimum


def endpoint_zone_witness(command, route, boxes, resources):
    bounds = command.endpoint_zone
    wall = min(rect_distance(bounds, box) for box in boxes)
    exit_clearance = min(rect_distance(bounds, area) for area in resources.values())
    if (point_rect_distance(route[-1], bounds) != 0 or wall < STATIC_MARGIN
            or exit_clearance < BODY_SWEEP + LOCALIZATION_XY + GOAL_TOLERANCE):
        raise ValueError(f"{command.robot}: endpoint zone fails nominal containment, wall or exit clearance")
    x0, y0, x1, y1 = bounds
    longest = sum(math.dist(a, b) for a, b in pairwise(route[:-1])) + max(
        math.dist(route[-2], point) for point in ((x0, y0), (x0, y1), (x1, y0), (x1, y1))
    )
    if command.release_g + longest/MAX_SPEED >= END_G:
        raise ValueError(f"{command.robot}: endpoint zone witness exceeds the fixed window")
    return dict(region_bounds=bounds, minimum_wall_clearance_m=round(wall, 3),
                minimum_resource_exit_clearance_m=round(exit_clearance, 3),
                longest_nominal_via_door_m=round(longest, 3))


def validate(case, boxes):
    current = dict(zip(ROBOTS, case.starts))
    initial = current.copy()
    separation = min(math.dist(a, b) for a, b in combinations(case.starts, 2))
    if separation < .70:
        raise ValueError(f"Spawn separation {separation:.3f} violates frozen launch gate")
    # Single-file body passage in the physical negative uses fixed cardinal body
    # orientation. It is deliberately outside the supported frozen Nav2 envelope.
    static = tuple(min(point_rect_distance(p, box) for box in boxes) for p in case.starts)
    rows = []
    previous = {}
    previous_release = None
    regions = {(r["robot"], r["release_g"]): r for r in case.goal_regions}
    region_witnesses = {}
    ordered = sorted(case.moves, key=lambda m: (m.release_g, m.robot))
    first_targets = {}
    for command in ordered:
        first_targets.setdefault(command.robot, command.route[-1])
    zones = [m.endpoint_zone for m in ordered if m.endpoint_zone is not None]
    if any(rect_distance(a, b) < .80 for a, b in combinations(zones, 2)):
        raise ValueError("Endpoint zones conflict with the frozen 0.80 m target mutex")
    for command in ordered:
        robot, g = command.robot, command.release_g
        if type(g) is not int or not START_G < g < END_G or g <= previous.get(robot, START_G):
            raise ValueError(f"Invalid release time for {robot}: G{g}")
        if g != previous_release:
            stationed = current.copy()
            previous_release = g
        previous[robot] = g
        route = (current[robot], *command.route)
        length = sum(math.dist(a, b) for a, b in pairwise(route))
        minimum_wall = min(segment_rect_distance(a, b, box)
                           for a, b in pairwise(route) for box in boxes)
        limit = (BODY_LATERAL_AT_YAW_ZERO + LOCALIZATION_XY
                 if case.physical_negative and robot != "tb3" else STATIC_MARGIN)
        if minimum_wall < limit or length <= GOAL_TOLERANCE or g + length/MAX_SPEED >= END_G:
            raise ValueError(f"{robot} G{g}: route fails static clearance, distinct-goal or window check")
        # For the simultaneous crossing rays, keep the other robot in its
        # pre-release staging pose, including when it shares this slot.
        if case.check_staged_scan_returns:
            blockers = {r: xy for r, xy in stationed.items() if r != robot}
        elif case.layout == "intersection-staged-v2" and g >= 55 and not case.serial_witness:
            blockers = ({"tb2": (-.11, -.89), "tb3": (-1.60, 2.80)} if robot == "tb1"
                        else {"tb1": (-1.11, .11), "tb3": (-1.60, 2.80)})
        else:
            blockers = {r: xy for r, xy in (current if case.serial_witness else initial).items() if r != robot}
        minimum_peer = min(point_segment_distance(p, a, b)
                           for p in blockers.values() for a, b in pairwise(route))
        if case.serial_witness and minimum_peer < PARKED_PEER_MARGIN:
            raise ValueError(f"{robot} G{g}: serial route is only {minimum_peer:.3f} m from a parked peer")
        gx, gy = route[-1]
        sx, sy = route[0]
        origin = (sx + LASER_X, sy)
        goal = (gx, gy)
        static_los = math.dist(origin, goal) < 10 and all(
            segment_rect_distance(origin, goal, box) > 1e-8 for box in boxes)
        peer_ray_clearance = min(point_segment_distance(p, origin, goal) for p in blockers.values())
        row = dict(
            robot=robot, release_g=g, static_waypoints=route,
            nominal_length_m=round(length, 3), earliest_arrival_g=round(g + length/MAX_SPEED, 3),
            minimum_wall_m=round(minimum_wall, 3), minimum_parked_peer_m=round(minimum_peer, 3),
            goal_resource_clearance_m={name: round(point_rect_distance(goal, bounds), 3)
                                       for name, bounds in case.resources.items()},
            goal_static_scan_line=static_los,
            scan_line_clear_of_nominal_parked_peers=peer_ray_clearance > BODY_SWEEP + LOCALIZATION_XY,
        )
        if case.check_staged_scan_returns or case.layout == "intersection-staged-v2":
            sensor = command.scan_from_room
            if sensor:
                # At the preceding room-mapping stage this peer can see the
                # receiver room. No through-wall scan by the goal owner is assumed.
                echo_margin = scan_wall_return_margin(
                    first_targets[sensor], goal, tuple(p for r, p in first_targets.items()
                                                       if r != sensor), boxes,
                )
                row["receiver_room_scan_source"] = sensor
            else:
                echo_margin = scan_wall_return_margin(route[0], goal, blockers.values(), boxes)
            if echo_margin < .15:
                raise ValueError(f"{robot} G{g}: wall-return fan or peer line-of-sight margin {echo_margin:.3f} m")
            row["scan_wall_return_beyond_goal_m"] = round(echo_margin, 3)
        if command.endpoint_zone is not None:
            row["endpoint_zone"] = endpoint_zone_witness(command, route, boxes, case.resources)
        if (robot, g) in regions:
            region = regions[robot, g]
            bounds = region["bounds"]
            x0, y0, x1, y1 = bounds
            # Use the common single-lane cross section even beside the wider bay.
            strip_x0, strip_y0, strip_x1, strip_y1 = case.free[0]
            if (point_rect_distance(goal, bounds) != 0 or region["max_offset_m"] > .10
                    or x0 < strip_x0+STATIC_MARGIN or x1 > strip_x1-STATIC_MARGIN
                    or y0 < strip_y0+STATIC_MARGIN or y1 > strip_y1-STATIC_MARGIN):
                raise ValueError(f"{robot} G{g}: optional target region leaves the safe straight strip")
            peer_clearance = min(point_rect_distance(p, bounds) for p in blockers.values())
            if peer_clearance < PARKED_PEER_MARGIN:
                raise ValueError(f"{robot} G{g}: optional target region clips parked peer margin")
            region_witnesses[robot, g] = dict(
                region, nominal_goal=goal, minimum_parked_peer_m=round(peer_clearance, 3),
            )
        rows.append(row)
        current[robot] = goal
    for (a, ga), (b, gb) in combinations(regions, 2):
        if a != b and ga == gb:
            boxes_at_release = sorted((regions[a, ga]["bounds"], regions[b, gb]["bounds"]))
            if boxes_at_release[1][0] - boxes_at_release[0][2] < .80:
                raise ValueError(f"G{ga}: optional goal regions can violate frozen target separation")
    return static, separation, rows, list(region_witnesses.values())


def digest(path):
    # The frozen READY/boot contract binds the exact scene and world bytes.
    return sha256(path.read_bytes()).hexdigest()


def write_json(path, content):
    path.write_text(json.dumps(content, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def generate(scenario_id, case, out_dir, physics_seed):
    folder = out_dir / scenario_id
    out_dir.mkdir(parents=True, exist_ok=True)
    if folder.exists():
        raise FileExistsError(f"{folder} already exists. Use a new output root to preserve it.")
    with TemporaryDirectory(dir=out_dir) as temporary:
        staging = Path(temporary) / scenario_id
        staging.mkdir()
        payload = write_fixture(scenario_id, case, staging, folder, physics_seed)
        staging.rename(folder)
    return payload


def write_fixture(scenario_id, case, folder, published_folder, physics_seed):
    world_path = folder / "world.sdf"
    scene_path = folder / "scene.json"
    goals_path = folder / "fixed-goals.json"
    write_sdf(world_path, f"exp02_{case.layout.replace('-', '_')}", physics_seed, collision_boxes(case.free))
    box_list = read_collision_boxes(world_path)
    static, separation, rows, region_witnesses = validate(case, box_list)
    certificate = no_exchange_certificate(case, box_list) if case.policy_negative else None
    # The frozen coverage evaluator uses a 0.25 m clearance plus raster loss.
    # For the chassis-only negative, use only the disconnected garage as its
    # seed to project obstacle geometry, and omit coverage-reference metrics.
    seeds = case.starts[-1:] if case.physical_negative else case.starts
    reference, touched = load_reference(world_path, REPO / "assets/gazebo_models", seeds)
    usable = ~reference.obstacles if case.physical_negative else reference.reference_free
    for row in rows:
        for point in row["static_waypoints"]:
            if not usable[reference.cell(point)]:
                raise ValueError(f"{point} outside usable collision-derived raster")
    world_hash = digest(world_path)
    scene = dict(
        id=f"exp02-{scenario_id}", split="EXP02_PREDECLARED_FIXED_TASKS", category=case.layout,
        world_relative_phase=(published_folder / world_path.name).relative_to(REPO).as_posix(),
        world_sha256=world_hash,
        source_provenance=dict(generator="workspace/rl02/maps.py::write_sdf",
                               layout_source="tools/exp02/scenarios.py",
                               exposure="Geometry and fixed goals qualified offline."),
        physics_seed=physics_seed,
        robots=[dict(name=robot, x=x, y=y, yaw=0.) for robot, (x, y) in zip(ROBOTS, case.starts)],
        wheel_contact_slip=1e-5, ode_solver_type="quick", rotation_shim=False, peer_timing=False,
        reference_bounds=reference.bounds,
        reference_area_m2=None if case.physical_negative else round(int(reference.reference_free.sum()) * GRID**2, 6),
        reference_boundary_connections=None if case.physical_negative else touched,
        spawn_clearance_m=[round(v, 6) for v in static],
        minimum_spawn_pair_m=round(separation, 6), maximum_autonomy_sim_s=END_G-START_G,
        maximum_decisions=23,
        qualification="Static fixed-task geometry. See fixed-goals.json for C0 feasibility and limits.",
    )
    c0 = dict(
        expectation=case.expected, static_serial_witness=case.serial_witness,
        physical_exchange_infeasible=case.physical_negative,
        static_and_hq_clearance_exchange_infeasible=case.policy_negative,
        eligible_for_a0=not case.physical_negative and not case.injections,
        coverage_reference_applicable=not case.physical_negative,
        required_static_center_clearance_m=round(STATIC_MARGIN, 6),
        hq_peer_clearance_m=HQ_PEER_RADIUS, parked_peer_witness_clearance_m=PARKED_PEER_MARGIN,
        localization_xy_allowance_m=LOCALIZATION_XY, runtime_validated=False,
        scope="Static route and scan-line witnesses, not Nav2/SLAM admission or execution results.",
    )
    ordered = sorted(case.moves, key=lambda m: (m.release_g, m.robot))
    goals = [dict(robot=m.robot, x=m.route[-1][0], y=m.route[-1][1], release_g=m.release_g, yaw=0.)
             for m in ordered]
    for goal, command in zip(goals, ordered):
        if command.endpoint_zone is not None:
            goal["endpoint_zone"] = command.endpoint_zone
    write_json(scene_path, scene)
    workorder = dict(
        scenario_id=scenario_id, frame_id="merge_map", start_g=START_G, end_g=END_G,
        task_source="fixed", resources=[dict(id=name, bounds=bounds)
                                        for name, bounds in case.resources.items()],
        goals=goals, injections=case.injections, c0_feasibility=c0, geometry_witness=rows,
        static_exchange_certificate=certificate,
    )
    if region_witnesses:
        workorder["goal_regions"] = region_witnesses
        workorder["goal_region_mode"] = "offline_or_explicitly_amended_workorder_only"
    write_json(goals_path, workorder)
    return dict(scenario_id=scenario_id, scene=str(published_folder / scene_path.name),
                goals=str(published_folder / goals_path.name),
                world=str(published_folder / world_path.name),
                scene_sha256=digest(scene_path), world_sha256=world_hash, c0_feasibility=c0)


def main():
    cases = fixtures()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True, choices=[*cases, "all"])
    parser.add_argument("--out-dir", type=Path, required=True, help="Output root within the MARL_NS3 checkout")
    parser.add_argument("--physics-seed", type=int, default=1430640880)
    args = parser.parse_args()
    out = args.out_dir.resolve()
    if not out.is_relative_to(REPO) or args.physics_seed < 0:
        parser.error("--out-dir must be inside MARL_NS3 and --physics-seed must be nonnegative")
    names = cases if args.scenario == "all" else [args.scenario]
    for name in names:
        print(json.dumps(generate(name, cases[name], out, args.physics_seed)), flush=True)


if __name__ == "__main__":
    main()
