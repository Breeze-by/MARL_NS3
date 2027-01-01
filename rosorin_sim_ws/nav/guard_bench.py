"""Gazebo independent drive lanes. No Nav2, SLAM, gateway, or physical devices.
Use ROS_DOMAIN_ID=83 GAZEBO_MASTER_URI=http://127.0.0.1:11483 ./ros.sh xvfb-run -a python3 -m nav.guard_bench
Append --cross for the single-lane moving obstacle (kinematic steps every 20 ms).
"""
import argparse
import json
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ContactsState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, Header
from tf2_msgs.msg import TFMessage

from drive.model import model
from nav.guard import attach, LIMIT, NEAR_M
from nav.room import box

LANES = {k: i-3 for i, k in enumerate([*LIMIT, 'obstacle', 'low'])}


def world():
    robots = []
    for key, y in LANES.items():
        robot = model(key, pose=f'0 {y} 0 0 0 0')
        robot = robot.replace('>cmd_vel<', '>guarded_cmd_vel<')
        if key == 'scan':
            robot = robot.replace('<namespace>/scan</namespace>',
                                  '<namespace>/scan</namespace><remapping>scan:=source</remapping>')
        if key == 'odom':
            robot = robot.replace('>odom<', '>source<')
        robots.append(robot)
    return f"""<sdf version="1.6"><world name="guard">
      <physics type="ode" name="phys"><max_step_size>0.001</max_step_size>
        <real_time_update_rate>250</real_time_update_rate></physics>
      {box('floor','0 0 -.05','8 10 .10')}
      {box('wall','3 0 .25','.1 9 .5')}
      {box('high_box','1.5 2 .15','.06 .2 .3')}
      {box('low_box','1.5 3 .03','.06 .2 .06')}
      {''.join(robots)}
      <plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>
    </world></sdf>"""


def run(folder, cross):
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('guard_bench')
    now = lambda: node.get_clock().now().nanoseconds
    gates, inputs, drive, pose, contacts, counts, distance = {}, {}, {}, {}, [], {}, {}
    log = (folder/'samples.jsonl').open('w')
    move = node.create_client(SetEntityState, '/set_entity_state')
    moving = []
    cut = False

    crossing = []

    def state(msg):
        for key, p, v in zip(msg.name, msg.pose, msg.twist):
            if key in LANES:
                pose[key] = [p.position.x, v.linear.x]
            if cross and key == 'high_box' and p.position.x < .5:
                crossing.append([now(), p.position.x, p.position.y])
        if len(pose) == len(LANES):
            print(json.dumps(dict(t=now(), xv=pose, latch=drive, box=crossing[-1:])), file=log)

    def contact(key, msg):
        counts[key] = counts.get(key, 0)+1
        if msg.states:
            contacts.append([key, now(), msg.states[0].collision2_name])

    def relay(publisher, msg):
        if not cut:
            publisher.publish(msg)

    node.create_subscription(ModelStates, '/model_states', state, qos_profile_sensor_data)
    for key in LANES:
        ns = '/'+key+'/'
        gates[key] = attach(node, ns)
        inputs[key] = [node.create_publisher(m, ns+topic, 1) for m, topic in (
            (Header, 'guard/heartbeat'), (TFMessage, 'tf'), (Twist, 'cmd_vel'))]
        node.create_subscription(ContactsState, ns+'contacts',
            lambda m,k=key: contact(k, m), qos_profile_sensor_data)
        node.create_subscription(Float64MultiArray, ns+'drive_diagnostics',
            lambda m,k=key: drive.update({k:m.data[14]}), qos_profile_sensor_data)
        if key in ('low', 'obstacle'):
            node.create_subscription(LaserScan, ns+'scan',
                lambda m,k=key: distance.update({k:min(distance.get(k,float('inf')),min(m.ranges))}),
                qos_profile_sensor_data)
        if key in ('odom', 'scan'):
            kind = Odometry if key == 'odom' else LaserScan
            pub = node.create_publisher(kind, ns+key, 1)
            node.create_subscription(kind, ns+'source', lambda m,p=pub: relay(p,m),
                                     qos_profile_sensor_data)

    def command():
        h = Header(stamp=node.get_clock().now().to_msg())
        tr = TransformStamped(header=Header(stamp=h.stamp, frame_id='map'), child_frame_id='odom')
        tr.transform.rotation.w = 1.
        cmd = Twist()
        if started:
            cmd.linear.x = .20
        for key, (beat, tf, vel) in inputs.items():
            if not cut or key != 'heartbeat':
                beat.publish(h)
            if not cut or key != 'map_tf':
                tf.publish(TFMessage(transforms=[tr]))
            if not cut or key != 'control':
                vel.publish(Twist() if key == 'low' and started and now()-started >= 1_250_000_000 else cmd)

    def wait(until):
        deadline = time.monotonic()+35
        while not until():
            if time.monotonic() > deadline:
                raise TimeoutError([(k, g.last, g.fault) for k,g in gates.items()])
            rclpy.spin_once(node, timeout_sec=.1)

    started = None
    node.create_timer(.05, command)
    wait(lambda: len(pose)==len(counts)==len(drive)==len(LANES) and move.service_is_ready()
         and all(len(g.last)==4 for g in gates.values()) and now()>1_000_000_000)
    started = now()
    wait(lambda: now()-started >= 1_000_000_000)
    cut = True
    fault_at = now()
    initial = pose.copy()

    def place(name, x, y, z):
        req = SetEntityState.Request()
        req.state.name = name
        req.state.pose.position.x = x
        req.state.pose.position.y = y
        req.state.pose.position.z = z
        req.state.pose.orientation.w = 1.
        moving.append(move.call_async(req))
    if cross:
        for i in range(51):
            wait(lambda: now()-fault_at >= i*20_000_000)
            place('high_box', .48, -.60+.024*i, .15)
    else:
        place('high_box', .45, 2., .15)
        place('low_box', .45, 3., .03)
    wait(lambda: now()-fault_at >= 1_000_000_000)
    cut = False
    restored = pose.copy()
    wait(lambda: now()-fault_at >= 2_000_000_000)
    data = {}
    for k, g in gates.items():
        passed = initial[k][1] > .15 and abs(pose[k][1]) < .005 and abs(restored[k][0]-pose[k][0]) < .003
        if k != 'low':
            deadline = 500_000_000 if cross else LIMIT.get(k, 300_000_000)+20_000_000
            passed &= drive[k] == 1 and g.fault == k and 0 <= g.when-fault_at <= deadline
        else:
            passed &= not g.fault and distance[k] > NEAR_M
        data[k] = dict(fault=g.fault, fault_after_s=(g.when-fault_at)*1e-9 if g.when else None,
                       x_before_v=initial[k], final_x_v=pose[k], latched=drive[k], contact_frames=counts[k],
                       extra_m=pose[k][0]-initial[k][0], min_ray_m=distance.get(k), passed=passed)
    ok = not contacts and all(f.done() and f.result().success for f in moving) and all(v['passed'] for v in data.values())
    report = dict(start_ns=started, cut_ns=fault_at, contacts=contacts, lanes=data, passed=ok)
    if cross:
        center_ns = next(t for t,x,y in crossing if y >= 0.)
        ok &= crossing[0][2] < -.5 and crossing[-1][2] > .5
        report.update(passed=ok, box_center_ns=center_ns, box_initial=crossing[0],
                      box_final=crossing[-1], box_velocity_mps=1.2)
    (folder/'results.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report))
    log.close()
    node.destroy_node()
    rclpy.shutdown()
    if not ok:
        raise SystemExit(1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--cross', action='store_true')
    args = parser.parse_args()
    if args.cross:
        LANES = {'obstacle': 0}
    out = Path(tempfile.mkdtemp(prefix='guard.', dir='/media/nav'))
    print(out, flush=True)
    path = out/'scene.world'
    path.write_text(world())
    with (out/'gazebo.log').open('w') as stream:
        gz = subprocess.Popen(['gzserver','--verbose','--seed','41083','-s','libgazebo_ros_init.so',
            str(path),'--ros-args','--params-file','/media/nav/clock.yaml','--'], stdout=stream, stderr=stream)
        try:
            run(out, args.cross)
        finally:
            gz.send_signal(signal.SIGINT)
            gz.wait(timeout=15)
