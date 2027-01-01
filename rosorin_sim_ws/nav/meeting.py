"""Open-loop two/three ROSOrin encounters. No Nav2, routing or deadlock resolution.

ROS_DOMAIN_ID=84 GAZEBO_MASTER_URI=http://127.0.0.1:11484 ./ros.sh xvfb-run -a python3 -m nav.meeting
"""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

from drive.check import read_pose
from drive.model import model, WHEELS
from drive.response import set_solver
from nav import guard
from nav.configure import FOOTPRINT
from nav.room import box

import rclpy
from gazebo_msgs.msg import ContactsState, LinkStates
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, Header
from tf2_msgs.msg import TFMessage

GROUPS = {'head_on': ('pair1', 'pair2'), 'three_way': ('tri1', 'tri2', 'tri3')}
ROBOTS = sum(GROUPS.values(), ())
CORNERS = json.loads(FOOTPRINT)
X, Y = [tuple(sorted(set(dim))) for dim in zip(*CORNERS)]


def gap(a,b):
    """Exact 2D distance between oriented Nav2 body rectangles at base_link poses."""
    best = math.inf
    separated = False
    for (x,y,yaw), (u,v,angle) in ((a,b),(b,a)):
        # Test both axes of each body, and both vertex-to-body directions.
        c,s = math.cos(yaw),math.sin(yaw)
        dx,dy = (u-x)*c+(v-y)*s, (v-y)*c-(u-x)*s
        c,s = math.cos(angle-yaw),math.sin(angle-yaw)
        local = [(dx+i*c-j*s,dy+i*s+j*c) for i,j in CORNERS]
        for bounds,values in zip((X,Y),zip(*local)):
            if min(values)>bounds[1] or max(values)<bounds[0]:
                separated = True
        for i,j in local:
            best = min(best, math.hypot(max(0,X[0]-i,i-X[1]),max(0,Y[0]-j,j-Y[1])))
    return best if separated else 0.


def scene():
    cars = []
    for y, group in zip((-1.6,1.6), GROUPS.values()):
        for i,key in enumerate(group):
            a = 2*math.pi*i/len(group)
            pose = f'{math.cos(a)} {y+math.sin(a)} 0 0 0 {a+math.pi}'
            cars.append(model(key, pose=pose).replace('>cmd_vel<','>guarded_cmd_vel<'))
    return f"""<sdf version="1.6"><world name="meeting">
      <physics type="ode" name="phys"><max_step_size>0.001</max_step_size>
        <real_time_update_rate>250</real_time_update_rate></physics>
      {box('floor','0 0 -.05','8 10 .10')}
      {box('wall','3 0 .25','.1 9 .5')}
      {''.join(cars)}
      <plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>
    </world></sdf>"""


def test(out, solver):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node = rclpy.create_node('meeting')
    now = lambda: node.get_clock().now().nanoseconds
    gates, pubs, drive, rays = {}, {}, {}, {}
    samples, collisions = [], []
    counts = {key:0 for key in ROBOTS}
    old = {key:0 for key in ROBOTS}
    start = None

    def state(msg):
        poses = {}
        for key in ROBOTS:
            i = msg.name.index(key+'::base_link')
            t = msg.twist[i]
            poses[key] = [*read_pose(msg.pose[i]), math.hypot(t.linear.x,t.linear.y), t.angular.z]
        samples.append(dict(t=now(),body=poses,drive=drive.copy(),rays=rays.copy()))

    def contact(key,msg,wheel):
        if not wheel:
            counts[key] += 1
        for s in msg.states:
            names = [s.collision1_name,s.collision2_name]
            if not any(n.startswith('floor::') for n in names):
                collisions.append([now(),key,*names])

    def record(k, msg):
        if start is not None and now()-start>=6_500_000_000 and msg.linear.x>0:
            old[k] += 1

    def send():
        h = Header(stamp=node.get_clock().now().to_msg())
        tr = TransformStamped(header=Header(stamp=h.stamp,frame_id='map'),child_frame_id='odom')
        tr.transform.rotation.w = 1.
        cmd = Twist()
        if start is not None:
            if 5_500_000_000 <= now()-start < 6_500_000_000:
                return  # one second without heartbeat, control or map TF
            cmd.linear.x = .20
        for beat, tf, vel in pubs.values():
            beat.publish(h)
            tf.publish(TFMessage(transforms=[tr]))
            vel.publish(cmd)

    node.create_subscription(LinkStates,'/link_states',state,qos_profile_sensor_data)
    for k in ROBOTS:
        ns = '/'+k+'/'
        gates[k] = guard.attach(node,ns)
        pubs[k] = [node.create_publisher(kind,ns+topic,1) for kind,topic in (
            (Header,'guard/heartbeat'),(TFMessage,'tf'),(Twist,'cmd_vel'))]
        node.create_subscription(Float64MultiArray,ns+'drive_diagnostics',
            lambda m,k=k:drive.update({k:[m.data[14],m.data[3]]}),10)
        node.create_subscription(Twist,ns+'cmd_vel',lambda m,k=k:record(k,m),10)
        node.create_subscription(LaserScan,ns+'scan',
            lambda m,k=k:rays.update({k:min(m.ranges)}),qos_profile_sensor_data)
        for name in ('contacts', *('wheel_contacts/'+w for w in WHEELS)):
            node.create_subscription(ContactsState,ns+name,
                lambda m,k=k,w=name!='contacts':contact(k,m,w),qos_profile_sensor_data)

    node.create_timer(.05,send)
    deadline = time.monotonic()+65
    while start is None or now()-start < 7_600_000_000:
        rclpy.spin_once(node,timeout_sec=.1)
        if time.monotonic()>deadline:
            raise TimeoutError([(k,g.last,g.fault) for k,g in gates.items()])
        if (start is None and samples and all(counts.values()) and len(drive)==len(ROBOTS)
                and all(len(g.last)==4 for g in gates.values()) and now()>1_000_000_000):
            start=now()

    (out/'trace.json').write_text(json.dumps(samples))
    rows = [r for r in samples if r['t']>=start]
    restored = [r for r in rows if r['t']>=start+6_500_000_000]
    robots, groups = {}, {}
    for k,g in gates.items():
        peak = max(r['body'][k][3] for r in rows)
        displacement = max(math.dist(restored[0]['body'][k][:2],r['body'][k][:2]) for r in restored)
        latched = all(r['drive'][k]==[1,0] for r in restored)
        final = max(r['body'][k][3] for r in restored)
        passed = (peak>.15 and g.fault=='obstacle' and start<g.when<start+5_500_000_000
                  and old[k]>0 and latched and displacement<.003 and final<.005)
        robots[k] = dict(peak_mps=peak, trigger_s=(g.when-start)*1e-9 if g.when else None,
                         fault=g.fault, contact_frames=counts[k], old_nonzero=old[k],
                         restored_latched_zero=latched, restored_max_m=displacement,
                         restored_max_mps=final, passed=passed)
    for group,keys in GROUPS.items():
        gaps = {a+'_'+b:min(gap(r['body'][a][:3],r['body'][b][:3]) for r in rows)
                for a,b in combinations(keys,2)}
        hits = [event for event in collisions if event[1] in keys]
        groups[group] = dict(min_footprint_gap_m=gaps, contact_reports=len(hits),
                             passed=not hits and min(gaps.values())>0 and all(robots[k]['passed'] for k in keys))
    result = dict(start_ns=start, near_m=guard.NEAR_M, solver=solver, groups=groups, robots=robots,
                  collisions=collisions, passed=all(g['passed'] for g in groups.values()))
    (out/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    print(groups,flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return result['passed']


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--near-m',type=float,default=guard.NEAR_M)
    parser.add_argument('--solver',choices=['sor1','sor0.9'])
    args = parser.parse_args()
    guard.NEAR_M = args.near_m  # isolated test process only
    out = Path(tempfile.mkdtemp(prefix='meeting.',dir='/media/nav'))
    print(out,flush=True)
    world = out/'scene.world'
    sdf = ET.fromstring(scene())
    set_solver(sdf,args.solver)
    ET.ElementTree(sdf).write(world)
    with (out/'gazebo.log').open('x') as log:
        server = subprocess.Popen(['gzserver','--verbose','--seed','41084','-s','libgazebo_ros_init.so',
            str(world),'--ros-args','--params-file','/media/nav/clock.yaml','--'],stdout=log,stderr=log)
        try:
            ok = test(out,args.solver)
        finally:
            server.send_signal(signal.SIGINT)
            server.wait(timeout=15)
    if not ok:
        raise SystemExit(1)
