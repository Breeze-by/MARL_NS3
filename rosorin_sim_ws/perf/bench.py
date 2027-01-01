"""Read-only recorded allocation microbenchmark. No publishers, subscribers or live ROS nodes."""
import argparse
import cProfile
import importlib.util
import json
from pathlib import Path
from statistics import median
from time import perf_counter
from types import SimpleNamespace
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
import numpy as np
from rclpy.clock import ROSClock
from rclpy.time import Time
from tf2_ros import Buffer

from diagnose import observed_row
from headquarters import GZHeadquarters, encode
from multi_robot_exploration.joint import _base_slot_mask, slot_mask, choice_to_slot
import nav2_goal_guard
from tools.exp04 import replay
from tools.exp05.assignment import select_joint
from tools.tb_comm.limits import with_limits
from tools.tb_hold import decision_timing as timing


CASES = {'tbov07': 6, 'tbov08': 59, 'tbov10': 103}
# Reuse the existing source-time costmap replay, including G26's recorded
# lookup failure. It must not be silently replaced by a newer transform.
prepare = with_limits(timing.select, [
    ("        dx,dy,yaw = row['local_from_shared']", """        if row.get('reason') == 'costmap_source_time_TF_unavailable':
            from tf2_ros import TransformException
            def unavailable(*args):
                raise TransformException(row['error'])
            tf = SimpleNamespace(lookup_transform=unavailable)
            node = SimpleNamespace(allocator=allocator, now=lambda:allocator.now, record=records.append,
                   tf={robot:tf}, navigation_costmaps={robot:(cost,row['receipt_stamp'])})
            return connect_seed(node,robot,grid,local,shared_inflated,local_inflated,start,
                                routing_shared_cells,use_approved_shared_route=snap.shared)
        dx,dy,yaw = row['local_from_shared']"""),
    ('    obs = replay.observe(allocator)', '    return allocator, records'),
])


def inputs(case, selected):
    saved = {}
    audits = {row['decision_id']: row for _,row in timing.events(case,{'exp04_candidates'})}
    def capture(snap, costs, central, original):
        if not original:
            return [], [], []
        seq = snap.decision['decision_id']
        snap.events['exp04_candidates'] = audits[seq]
        saved[seq] = snap, costs, original
        return [], [], []
    with patch.object(timing,'select',capture), patch.object(timing,'DELAYS',(0,)):
        for row in timing.replay_case(case, (case/'bag').glob('*.db3'), only=selected):
            if not row['exact']:
                raise ValueError(row)
    if set(saved) != selected:
        raise ValueError('Missing a recorded decision')
    return saved


def setup(item):
    snap, costs, original = item
    allocator, records = prepare(snap, costs, snap.central, original)
    # The original replay adds dx/dy directly. Here exercise the same C91
    # local_goal_valid, tf2 Buffer, point transform and Smac guard as runtime.
    node = object.__new__(GZHeadquarters)
    node._clock = ROSClock()
    node._clock._set_ros_time_is_active(True)
    node._clock.set_ros_time_override(Time(seconds=allocator.now))
    node.events = SimpleNamespace(name='/tmp/unused')
    node.local_maps = snap.own
    node.shared_navigation_map_active = snap.shared
    node.shared_navigation_maps = snap.navigation
    node.system_variant = 'peer-compact-v1'
    node.peer_keepout_state = snap.peer
    node.allocator = allocator
    node.tf = {}
    for robot,(x,y,angle) in snap.transforms.items():
        if angle != 0:
            raise ValueError('Expected an axis-aligned transform')
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'map','merge_map'
        tf.transform.translation.x, tf.transform.translation.y = x,y
        tf.transform.rotation.w = 1.
        buf = node.tf[robot] = Buffer()
        buf.set_transform_static(tf,'recorded')
    guard = json.loads(Path('/mnt/net01/config/NAVIGATION_SMAC2D_FLOOR_V4.json').read_text())
    nav2_goal_guard.install_goal_guard(node, dict(nav2_goal_guard=guard['goal_guard'],shared_navigation_map=True))
    allocator.local_goal_valid = node.goal_valid
    return allocator, records


def check(snap, orig, alloc, seeds, obs, act, detail):
    recorded = replay._index(snap.events,'gz01_seed_connection')
    for record in seeds:
        match = recorded[record['robot']]
        for key, value in record.items():
            if key != 'local_from_shared' and json.loads(timing.compact(value)) != match.get(key):
                raise ValueError(('seed',record['robot'],key))
    d = snap.decision
    checks = [(e['robot'],e['target'],e['separation_by_peer_m'],e['admitted'])
              for e in snap.events['active_route_guard_candidate']]
    audit = alloc.exp04_audit
    stages = {robot: {k:v for k,v in stats.items() if k!='detection_ms'}
              for robot,stats in audit.robots.items()}
    for robot, stats in stages.items():
        original = snap.events['exp04_candidates']['stages'][robot]
        if stats!={k:v for k,v in original.items() if k!='detection_ms'}:
            raise ValueError(f'F1 stages differ for {robot}')
    if (not np.array_equal(encode(obs), snap.trace['encoded_inputs'])
            or not np.array_equal([choice_to_slot(i) for i in act.choices], snap.trace['slots'])):
        raise ValueError('701-vector or policy slots differ')
    for key in ('rows','solver','retries','raw_conflicts'):
        if json.loads(timing.compact(detail[key])) != orig[key]:
            raise ValueError('A2 evidence differs: '+key)
    if len(seeds)!=3 or alloc.route_checks!=checks:
        raise ValueError('seed count or route checks differ')
    if observed_row(obs)!=d['observed_state_and_candidates']:
        raise ValueError('observation mismatch')
    for mask,key in ((_base_slot_mask,'original_conditional_masks'), (slot_mask,'actual_conditional_masks')):
        if not np.array_equal([mask(obs,i,act.choices[:i]) for i in range(3)],d[key]):
            raise ValueError('mask mismatch')
    if (list(act.choices)!=d['choices'] or list(act.choices)!=orig['choices']
            or list(detail['raw_choices'])!=orig['raw_choices']):
        raise ValueError('A2 mismatch')
    return dict(groups=audit.groups, stages=stages, reachable=audit.reachable,
                generated=audit.generated, ranked=audit.raw, visible=audit.visible,
                seeds=seeds, route_checks=alloc.route_checks,
                observation=observed_row(obs), actions=act.choices)


def measure(item, repeat, profile):
    snap, _, original = item
    times = []
    baseline = None
    for i in range(repeat+int(profile)):
        alloc, seeds = setup(item)
        profiling = i == repeat
        if profiling:
            profiler = cProfile.Profile()
            profiler.enable()
        t = perf_counter()
        obs = replay.observe(alloc)
        elapsed = perf_counter()-t
        if profiling:
            profiler.disable()
            import pstats
            pstats.Stats(profiler).strip_dirs().sort_stats('cumulative').print_stats(22)
        else:
            times.append(round(elapsed*1000,3))
        act, detail = select_joint(obs,'A2')
        actual = check(snap,original,alloc,seeds,obs,act,detail)
        if baseline is not None:
            compare(baseline,actual)
        baseline = actual
    return baseline,times


def compare(a,b):
    for key in a:
        if a[key] != b[key]:
            raise ValueError(f'Candidate mismatch: {key}')


def main():
    from contextlib import ExitStack
    from multi_robot_exploration.control import HeadquartersControl
    from tools.exp04 import adapter, frontiers

    p = argparse.ArgumentParser()
    p.add_argument('--task', choices=CASES, default='tbov07')
    p.add_argument('--g', type=int, nargs='+', help='Only these simulated decision seconds')
    p.add_argument('--candidate', type=Path)
    p.add_argument('--baseline', type=Path)
    p.add_argument('--repeat', type=int, default=1)
    p.add_argument('--profile', action='store_true')
    p.add_argument("--inputs-only",action="store_true",help="Check original evidence binding without running an allocator")
    args = p.parse_args()
    case = Path('/mnt/local-runs')/args.task/'p1f1a2'
    if args.task in ('tbov08','tbov10') and not args.baseline:
        args.baseline = case.parents[1]/'tbov08/rosorin/allocator_fast.py'
    selected = {g-20 for g in args.g} if args.g else set(range(1,CASES[args.task]+1))
    data = inputs(case,selected)
    if args.inputs_only:
        print("Inputs bound:", sorted(20+i for i in data))
        return
    reference = {}
    for label, path in (('baseline',args.baseline),('candidate',args.candidate)):
        if label=='candidate' and not path:
            break
        with ExitStack() as stack:
            if path:
                # Restore all four hooks installed by the original optimizer
                # before loading the candidate module in the same interpreter.
                for obj,name in ((adapter,'install_allocator'),(frontiers,'detect'),
                                 (HeadquartersControl,'local_point')):
                    stack.enter_context(patch.object(obj,name,getattr(obj,name)))
                stack.enter_context(patch.object(adapter.CandidateAudit,'first_valid',None,create=True))
                module = importlib.util.spec_from_file_location(label,path)
                fast = importlib.util.module_from_spec(module)
                module.loader.exec_module(fast)
                fast.install()
            for seq,item in data.items():
                result,times = measure(item,args.repeat,args.profile and (not args.candidate or label=='candidate'))
                if label=='baseline':
                    reference[seq] = result
                else:
                    compare(reference.pop(seq), result)
                print(json.dumps(dict(G=seq+20,implementation=label,raw_candidates=[
                    len(c) for c in result['generated'].values()],choices=result['actions'],
                    times_ms=times,median_ms=median(times),exact=True)),flush=True)


if __name__=='__main__':
    main()
