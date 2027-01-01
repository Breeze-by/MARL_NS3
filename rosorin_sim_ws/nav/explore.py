"""One ROSOrin, local SLAM only. Replay map receipts for scoring after shutdown."""
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from gazebo_msgs.msg import ContactsState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64MultiArray
from tf2_ros import Buffer, TransformListener

sys.path[:0] = ['/mnt','/mnt/net01','/mnt/workspace/gz01','/mnt/workspace/src/multi_robot_exploration']
from candidate_clearance import candidate_costmap_scope
from nav2_goal_guard import costmap_floor_cell
from multi_robot_exploration.allocation import Allocator
from room_coordination import route_admission
from tools.exp04 import adapter
from tools.exp05.assignment import select_joint


def run(folder, mode='fixed', budget=120):
    if mode not in ('fixed','deploy') or budget<=0 or (mode=='fixed' and budget!=120):
        raise ValueError((mode,budget))
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-r','/tf:=/tb1/tf',
                      '-r','/tf_static:=/tb1/tf_static'])
    node = rclpy.create_node('local_exploration', namespace='/tb1')
    tf = Buffer()
    listener = TransformListener(tf, node)
    action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    stop = node.create_publisher(Bool, 'motion_stop', 1)
    now = lambda: node.get_clock().now().nanoseconds
    route_admission.install_allocator(Allocator)
    adapter.install_allocator(Allocator, 'F1')
    allocator = Allocator(robot_ids=('tb1',), candidate_mode='rl04_approach_v2',
                          local_navigation_grid=lambda robot, m: m['cells'], navigation_path_budget_m=23.4)
    allocator.room_coordination_active = lambda: False
    allocator.self_body_route_exclusion = allocator.planner_goal_admissibility = True
    maps, contacts, last, steps = [], [], {}, []
    capture = folder/'capture'
    capture.mkdir()
    grid = None
    if mode=='deploy':
        allocator.local_goal_valid = lambda robot,x,y: costmap_floor_cell(grid,x,y)==0

    def receive(msg):
        nonlocal grid
        grid = msg
        stamp = now()
        last['map'] = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        path = capture/f'{len(maps):06d}.cdr'
        path.write_bytes(serialize_message(msg))
        maps.append(dict(capture_node_sim_ns=stamp, cdr_file=path.name))
        info, origin = msg.info, msg.info.origin.position
        cells = np.asarray(msg.data).reshape(info.height, info.width)
        allocator.update_map(cells, info.resolution, (origin.x,origin.y), stamp/1e9, '/tb1/map')

    def contact(msg):
        last['contacts'] = now()
        for state in msg.states:
            contacts.append([now(),state.collision1_name,state.collision2_name])

    node.create_subscription(OccupancyGrid, 'map', receive,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(ContactsState, 'contacts', contact, qos_profile_sensor_data)
    node.create_subscription(LaserScan, 'scan', lambda msg: last.update(
        scan=rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds), qos_profile_sensor_data)
    node.create_subscription(Float64MultiArray, 'drive_diagnostics',
                             lambda msg: last.update(drive=list(msg.data)), 10)

    def spin_until(condition, timeout):
        limit = time.monotonic()+timeout
        while not condition():
            if time.monotonic() > limit:
                raise TimeoutError(f'No progress at {now()}, streams {last.keys()}')
            rclpy.spin_once(node, timeout_sec=.1)

    handle = result = None
    start = None
    reason = 'budget'
    quiet = []
    try:
        spin_until(lambda: maps and action.server_is_ready() and stop.get_subscription_count()
                   and 'drive' in last and 'contacts' in last
                   and tf.can_transform('map','base_footprint',rclpy.time.Time()), 40)
        start = now()
        wall_start = time.monotonic()
        for tick in range(1,budget+1):
            spin_until(lambda: now() >= start+tick*10**9 or contacts, 15)
            if contacts:
                reason = 'contact'
                break
            if tick == budget:
                break
            tf_msg = tf.lookup_transform('map','base_footprint',rclpy.time.Time())
            tf_stamp = rclpy.time.Time.from_msg(tf_msg.header.stamp).nanoseconds
            if mode == 'deploy' and (now()-last.get('scan',0)>400_000_000 or
                    now()-tf_stamp>400_000_000 or now()-last['map']>2_000_000_000):
                reason = 'stale_observation'
                break
            begin = time.monotonic()
            allocator.tick(now()/1e9)
            if result is not None and result.done():
                status = {4:'succeeded',5:'canceled',6:'aborted'}[result.result().status]
                allocator.finish('tb1', token, status)
                handle = result = None
            tr = tf_msg.transform
            p, q = tr.translation, tr.rotation
            pose = (p.x,p.y,2*math.atan2(q.z,q.w))
            allocator.update_robot('tb1', pose, now()/1e9, (0.,0.,0.))
            with candidate_costmap_scope(.25):
                obs = allocator.get_observation()
                decision, _ = select_joint(obs,'A2')
                goals, rejected = allocator.apply(obs, decision)
            if rejected:
                raise RuntimeError(rejected)
            row = dict(t=tick,sim_ns=now(),pose=pose,choice=decision.choices[0],maps=len(maps))
            row['compute_s'] = time.monotonic()-begin
            row['frontiers'] = allocator.exp04_audit.robots['tb1']['retained']
            row['known'] = int(np.count_nonzero(obs['map']['cells'] >= 0))
            steps.append(row)
            if mode == 'deploy' and handle is None and not goals and obs['wait_mask'][0]:
                quiet.append(row)
                # Require at least five simulated seconds of fresh idle observations.
                quiet = quiet[-6:]
                if (len(quiet)==6 and row['sim_ns']-quiet[0]['sim_ns']>=5_000_000_000
                        and quiet[0]['maps']<row['maps'] and
                        max(s['known'] for s in quiet)-min(s['known'] for s in quiet)<=8):
                    clear = (not any(s['frontiers'] for s in quiet) and allocator.history
                             and allocator.history[-1]['status']=='succeeded')
                    reason = 'frontiers_exhausted' if clear else 'blocked'
                    print(json.dumps(row),flush=True)
                    break
            else:
                quiet.clear()
            if goals:
                (x,y),token = goals['tb1']
                row['goal'] = [x,y]
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp = node.get_clock().now().to_msg()
                goal.pose.pose.position.x, goal.pose.pose.position.y = float(x),float(y)
                goal.pose.pose.orientation.w = 1.
                request = action.send_goal_async(goal)
                spin_until(request.done, 4)
                if not request.result().accepted:
                    allocator.finish('tb1', token, 'rejected')
                else:
                    handle = request.result()
                    result = handle.get_result_async()
                    allocator.accepted('tb1',token,bytes(handle.goal_id.uuid).hex())
            print(json.dumps(row),flush=True)
    finally:
        end = now()
        wall_s = time.monotonic()-wall_start if start is not None else None
        stop.publish(Bool(data=True))
        if handle is not None and not result.done():
            handle.cancel_goal_async()
        spin_until(lambda: last['drive'][14] and max(map(abs,last['drive'][5:13])) < .01
                   and (result is None or result.done()), 15)
        if result is not None:
            allocator.tick(now()/1e9)
            allocator.finish('tb1',token,{4:'succeeded',5:'canceled',6:'aborted'}[result.result().status])
        (capture/'index.json').write_text(json.dumps(maps))
        record = dict(start_ns=start,end_ns=end,steps=steps,history=allocator.history,
                      contacts=contacts,final=last,stopped=True,mode=mode,budget_s=budget,
                      end_reason=reason,wall_s=wall_s)
        (folder/'run.json').write_text(json.dumps(record,indent=2))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    run(Path(sys.argv[1]), sys.argv[2] if len(sys.argv)>2 else 'fixed',
        int(sys.argv[3]) if len(sys.argv)>3 else 120)
