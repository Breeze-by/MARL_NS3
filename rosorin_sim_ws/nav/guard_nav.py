"""Stop an executing Nav2 action by removing a test heartbeat in one Gazebo room.
ROSORIN_SIM_CONTROL=1 ROS_DOMAIN_ID=83 GAZEBO_MASTER_URI=http://127.0.0.1:11483 ./ros.sh xvfb-run -a python3 -m nav.guard_nav
"""
import json
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ContactsState, ModelStates
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, Header
from nav.guard import attach
from nav.room import room


def verify(out):
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('guard_nav', namespace='/tb1')
    now = lambda: node.get_clock().now().nanoseconds
    gate = attach(node)
    publish = node.create_publisher(Header, 'guard/heartbeat', 1)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    tracking, contacts, commands, drive = [], [], [], []
    online = True

    def state(msg):
        i = msg.name.index('tb1')
        tracking.append([now(),msg.pose[i].position.x,msg.twist[i].linear.x])

    def send():
        if online:
            publish.publish(Header(stamp=node.get_clock().now().to_msg()))

    def wait(done, timeout=20):
        end = time.monotonic()+timeout
        while not done():
            if time.monotonic() >= end:
                raise TimeoutError((gate.last, gate.fault, tracking[-1:], drive[-1:], commands[-1:]))
            rclpy.spin_once(node, timeout_sec=.1)

    node.create_timer(.1, send)
    node.create_subscription(ModelStates, '/model_states', state, qos_profile_sensor_data)
    node.create_subscription(ContactsState, 'contacts', lambda m: contacts.append(len(m.states)), qos_profile_sensor_data)
    node.create_subscription(Twist, 'cmd_vel', lambda m: commands.append([now(),m.linear.x,m.angular.z]), 1)
    node.create_subscription(Float64MultiArray, 'drive_diagnostics', lambda m: drive.append(m.data[14]), 10)
    wait(lambda: tracking and drive and contacts and len(gate.last)==4 and client.server_is_ready()
         and 'Managed nodes are active' in (out/'nav.log').read_text(), 45)
    goal = NavigateToPose.Goal()
    goal.pose.header = Header(stamp=node.get_clock().now().to_msg(), frame_id='map')
    goal.pose.pose.position.x = 1.75
    goal.pose.pose.orientation.w = 1.
    action = client.send_goal_async(goal)
    wait(action.done)
    handle = action.result()
    if not handle.accepted:
        raise RuntimeError('Goal rejected by Nav2')
    wait(lambda: tracking[-1][2] > .15 or gate.fault)
    online = False
    cut, start = now(), tracking[-1]
    wait(lambda: now()-cut >= 1_000_000_000)
    online = True
    restored = tracking[-1]
    wait(lambda: now()-cut >= 2_000_000_000)
    last = tracking[-1]
    old_motion = sum(t>cut+1_000_000_000 and bool(x or w) for t,x,w in commands)
    passed = (gate.fault=='heartbeat' and gate.when>cut and start[2]>.15 and old_motion>0
              and abs(last[1]-restored[1])<.003 and abs(last[2])<.005 and drive[-1]==1 and not any(contacts))
    result = dict(passed=passed, cut_ns=cut, fault=gate.fault, triggered_ns=gate.when,
                  start_t_x_v=start, restored_t_x_v=restored, end_t_x_v=last, extra_m=last[1]-start[1],
                  old_nonzero=old_motion, latch=drive[-1], contact_frames=len(contacts), contacts=sum(contacts))
    print(result, flush=True)
    (out/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    (out/'trace.json').write_text(json.dumps(dict(t_x_v=tracking, t_v_w=commands)))
    cancel = handle.cancel_goal_async()
    wait(cancel.done)
    node.destroy_node()
    rclpy.shutdown()
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    out = Path(tempfile.mkdtemp(prefix='guard-nav.', dir='/media/nav'))
    print(out, flush=True)
    path = out/'scene.world'
    sdf = room('tb1',True).replace('>cmd_vel<','>guarded_cmd_vel<')
    path.write_text(sdf.replace('</world>', '<plugin name="state" filename="libgazebo_ros_state.so">'
                                '<update_rate>50</update_rate></plugin></world>'))
    with (out/'gazebo.log').open('w') as physics, (out/'nav.log').open('w') as nav:
        gz = subprocess.Popen(['gzserver','--verbose','--seed','41083','-s','libgazebo_ros_init.so',
            str(path),'--ros-args','--params-file','/media/nav/clock.yaml','--'], stdout=physics, stderr=physics)
        stack = subprocess.Popen(['ros2','launch','/media/nav/single.launch.py','use_ekf:=true'], stdout=nav, stderr=nav)
        try:
            verify(out)
        finally:
            stack.send_signal(signal.SIGINT)
            gz.send_signal(signal.SIGINT)
            stack.wait(timeout=20)
            gz.wait(timeout=15)
