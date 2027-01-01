"""ROSOrin single-car deployment trials. Only the observer reads model states."""
import csv
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from gazebo_msgs.msg import ModelStates, ContactsState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path as Plan, OccupancyGrid
from rclpy.action import ActionClient
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64MultiArray
from tf2_ros import Buffer, TransformListener

from nav.room import box, room
sys.path.insert(0, '/mnt/net01')
from nav2_goal_guard import costmap_floor_cell


def scene(name, rate):
    arena = ET.fromstring(room('tb1', use_ekf=True))
    world = arena.find('world')
    world.find('physics/real_time_update_rate').text = str(int(rate*1000))
    ET.SubElement(ET.SubElement(world,'plugin',name='state',
                  filename='libgazebo_ros_state.so'),'update_rate').text = '50'
    if name.startswith('door') or name == 'blocked':
        world.remove(world.find("model[@name='pillar']"))
        gap = 0 if name == 'blocked' else int(name[4:])/100
        length = 2.15-gap/2
        for i, sign in enumerate([-1,1]):
            world.append(ET.fromstring(box(f'partition{i}',f'.9 {sign*(gap+length)/2} .4',
                                           f'.12 {length} .8')))
    elif name.startswith('loop-'):
        world.append(ET.fromstring(box('table','-.85 .55 .35','.55 .9 .7')))
        world.append(ET.fromstring(box('cabinet','-2 -1.85 .5','.85 .5 1')))
    elif name == 'yaw2':
        pose = world.find(".//sensor[@name='ms200']/pose")
        values = pose.text.split()
        values[-1] = str(float(values[-1])+math.radians(2))
        pose.text = ' '.join(values)
    elif name in ('delayed', 'sparse'):
        ros = world.find(".//plugin[@name='rosorin_ms200']/ros")
        ET.SubElement(ros,'remapping').text = 'scan:=scan_source'
    elif name not in ('pillar','straight'):
        raise ValueError(name)
    return ET.tostring(arena,encoding='unicode')


def route(name):
    if name in ('straight','delayed','sparse','yaw2'):
        return [(1.5,0.,0.)]
    if name.startswith('door') or name=='blocked':
        return [(1.8,0.,0.)]
    if name.startswith('loop-'):
        return [(1.75,0.,0.),(1.75,1.6,1.57),(-1.75,1.6,3.14),
                (-1.75,-.85,-1.57),(0.,-.85,0.),(0.,0.,0.)]
    return [(1.75,.95,0.)]


def run(name, out, rate, planner, arrival):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-r','/tf:=/tb1/tf',
                      '-r','/tf_static:=/tb1/tf_static'])
    node = rclpy.create_node('qualification', namespace='/tb1')
    tf = Buffer()
    listener = TransformListener(tf, node)
    action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    stop = node.create_publisher(Bool,'motion_stop',1)
    param = node.create_client(GetParameters,'/tb1/controller_server/get_parameters')
    def now():
        return node.get_clock().now().nanoseconds/1e9

    obs = {}
    contacts = []
    samples = []
    plans = []
    def plan(m):
        if m.poses:
            p = m.poses[-1].pose.position
            plans.append([now(),p.x,p.y])
    node.create_subscription(Plan,'plan',plan,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'map',lambda m: obs.update(grid=m),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def capture(m):
        p = m.pose[m.name.index('tb1')]
        obs['truth'] = (p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
    def contact(m):
        obs['contact'] = now()
        if m.states and not contacts:
            stop.publish(Bool(data=True))
        contacts.extend((now(),s.collision1_name,s.collision2_name) for s in m.states)
    def sample():
        t = tf.lookup_transform('map','base_footprint',rclpy.time.Time())
        p,q = t.transform.translation,t.transform.rotation
        est = (p.x,p.y,2*math.atan2(q.z,q.w))
        samples.append((now(),*obs['truth'],*est,now()-rclpy.time.Time.from_msg(t.header.stamp).nanoseconds/1e9))
        return est
    node.create_subscription(ModelStates,'/model_states',capture,1)
    node.create_subscription(ContactsState,'contacts',contact,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'scan',lambda m: obs.update(scan=m),qos_profile_sensor_data)
    node.create_subscription(Float64MultiArray,'drive_diagnostics',lambda m: obs.update(drive=m.data),10)
    def wait(condition,seconds=12):
        limit = time.monotonic()+seconds
        while not condition():
            if time.monotonic()>limit:
                raise TimeoutError(f'{now()} {obs.keys()}')
            rclpy.spin_once(node,timeout_sec=.1)
    def stopped():
        return max(map(abs,obs['drive'][5:13]))<.01
    results = []
    report = dict(scene=name,rate=rate,results=results,contacts=contacts,plans=plans,planner=planner,
                  arrival=arrival, assessment_frame='base_footprint')
    try:
        wait(lambda: len(obs)==5 and stop.get_subscription_count() and action.server_is_ready()
             and param.service_is_ready() and tf.can_transform('map','base_footprint',rclpy.time.Time()),30)
        params = param.call_async(GetParameters.Request(
            names=['goal_checker.xy_goal_tolerance','FollowPath.xy_goal_tolerance',
                   'goal_checker.plugin','FollowPath.sim_time','FollowPath.trans_stopped_velocity']))
        wait(params.done)
        values = params.result().values
        report['xy_tolerances_m'] = [p.double_value for p in values[:2]]
        report.update(checker=values[2].string_value, rollout_s=values[3].double_value,
                      turn_speed_mps=values[4].double_value)
        if report['xy_tolerances_m'] != [.1,.1]:
            raise ValueError(report)
        wall = time.monotonic()
        start = now()
        for x,y,yaw in route(name):
            # Manual test goals use the planner's allow_unknown setting within
            # the map. Autonomous exploration separately requires observed free.
            cell = costmap_floor_cell(obs['grid'],x,y)
            if cell is None or cell>0:
                results.append(dict(target=[x,y],status='rejected_by_map',cell=cell))
                break
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            pose = goal.pose.pose
            pose.position.x,pose.position.y = x,y
            pose.orientation.z,pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            begin = now()
            request = action.send_goal_async(goal)
            wait(request.done)
            handle = request.result()
            if not handle.accepted:
                results.append(dict(target=[x,y],status='rejected'))
                break
            result = handle.get_result_async()
            while not result.done() and not contacts and now()-begin<55:
                sample()
                t = now()+.05
                wait(lambda: now()>=t or result.done() or contacts)
            timeout = not result.done() and not contacts
            if not result.done():
                stop.publish(Bool(data=True))
                handle.cancel_goal_async()
                wait(result.done)
            status = {4:'succeeded',5:'canceled',6:'aborted'}[result.result().status]
            terminal = sample()
            t = now()+.6
            wait(lambda: now()>=t and stopped())
            final = sample()
            endpoint = plans[-1][1:] if plans and plans[-1][0]>=begin else None
            results.append(dict(target=[x,y],cell=cell,status=status,timeout=timeout,duration=now()-begin,
                           endpoint=endpoint,endpoint_error_m=math.dist(final[:2],endpoint) if endpoint else None,
                           terminal_error_m=math.dist(terminal[:2],(x,y)),
                           settled_error_m=math.dist(final[:2],(x,y)),
                           truth_error_m=math.dist(obs['truth'][:2],(x,y)),
                           body_cleared=obs['truth'][0]>.96+.18 if name.startswith('door') else None))
            print(results[-1],flush=True)
            if status!='succeeded' or contacts:
                break
        report.update(sim_s=now()-start,wall_s=time.monotonic()-wall)
    finally:
        stop.publish(Bool(data=True))
        wait(lambda:'drive' in obs and obs['drive'][14] and stopped())
        report['stop_latched']=True
        with (out/'track.csv').open('w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['sim_s','x','y','yaw','est_x','est_y','est_yaw','tf_age_s'])
            writer.writerows(samples)
        (out/'result.json').write_text(json.dumps(report,indent=2))
        node.destroy_node()
        rclpy.shutdown()
    if name=='blocked' and results[0]['status']=='rejected_by_map' and not contacts:
        return
    if contacts or any(r['status']!='succeeded' or r['timeout'] or r['settled_error_m']>.1 or
                       r['truth_error_m']>.1 or r['body_cleared'] is False for r in results):
        raise SystemExit(1)


if __name__ == '__main__':
    if sys.argv[1]=='world':
        xml=scene(sys.argv[2],float(sys.argv[3]))
        if sys.argv[4:]==['parking']:
            from drive.response import set_solver
            root=ET.fromstring(xml)
            set_solver(root,'sor0.9')
            xml=ET.tostring(root,encoding='unicode')
        print(xml)
    else:
        run(sys.argv[2],Path(sys.argv[3]),float(sys.argv[4]),sys.argv[5],sys.argv[6])
