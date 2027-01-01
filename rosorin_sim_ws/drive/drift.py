"""Observe zero-input Gazebo drift, wheel odometry, EKF and SLAM in a room."""
import csv
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

from drive.check import read_pose
from drive.response import delta, set_solver
from xml.etree import ElementTree as ET
from nav.room import room


def observe(writer, duration):
    rclpy.init()
    node = rclpy.create_node('drift',namespace='/tb1')
    current = {}
    def wheel(msg):
        stamp = msg.header.stamp
        current['ms'] = stamp.sec * 1000 + stamp.nanosec // 1_000_000
        current['raw'] = read_pose(msg.pose.pose)
    def tf(msg):
        for edge in msg.transforms:
            if edge.header.frame_id=='map' and edge.child_frame_id=='odom':
                t = edge.transform
                current['tf'] = t.translation.x, t.translation.y, read_pose(Pose(orientation=t.rotation))[2]

    node.create_subscription(Odometry,'odom_raw',wheel,10)
    node.create_subscription(Odometry,'odom',lambda m:current.update(ekf=read_pose(m.pose.pose)),10)
    node.create_subscription(TFMessage,'tf',tf,100)
    node.create_subscription(Float64MultiArray,'drive_diagnostics',
                             lambda m:current.update(seq=m.data[1]),10)
    node.create_subscription(ModelStates,'/model_states',
                             lambda m:current.update(actual=read_pose(m.pose[m.name.index('tb1')])),1)
    fields=['actual','raw','ekf','slam']
    writer.writerow(['elapsed_ms','host_s','command_seq']+
        [f'{k}_{v}' for k in fields for v in ('x_m','y_m','yaw_rad')])
    start = None
    deadline = time.monotonic()+40
    while True:
        if time.monotonic()>deadline:
            raise TimeoutError(current)
        rclpy.spin_once(node,timeout_sec=.2)
        if len(current)<6 or current['ms']<10_000:
            continue
        if start is not None and current['ms']<due:
            continue
        x,y,a = current['ekf']
        X,Y,A = current['tf']
        current['slam'] = X+x*math.cos(A)-y*math.sin(A), Y+x*math.sin(A)+y*math.cos(A), A+a
        if start is None:
            start=current.copy()
            wall=time.monotonic()
            due=current['ms']
        elapsed=current['ms']-start['ms']
        row = [elapsed,time.monotonic()-wall,current['seq']]
        for k in fields:
            row.extend(delta(start[k],current[k]))
        writer.writerow(row)
        if elapsed>=duration*1000:
            break
        due+=1000
        deadline=time.monotonic()+10
    node.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir()
    scene=out/'room.world'
    room_xml=ET.fromstring(room('tb1', True))
    set_solver(room_xml, sys.argv[3] if len(sys.argv)>3 else None)
    room_xml.find('world/physics/real_time_update_rate').text = str(int(sys.argv[4])) if len(sys.argv)>4 else '1000'
    room_xml.find('world').append(ET.fromstring(
        '<plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>'))
    ET.ElementTree(room_xml).write(scene)
    with (out/'gazebo.log').open('x') as gz, (out/'nav.log').open('x') as nav, (out/'trace.csv').open('x', buffering=1) as trace:
        server=subprocess.Popen(['gzserver','--seed','1031','-s','libgazebo_ros_init.so',str(scene),
                                 '--ros-args','--params-file','/media/nav/clock.yaml','--'],stdout=gz,stderr=subprocess.STDOUT)
        stack=subprocess.Popen(['ros2','launch','/media/nav/single.launch.py','use_ekf:=true'],stdout=nav,stderr=subprocess.STDOUT)
        try:
            observe(csv.writer(trace),int(sys.argv[2]))
        finally:
            for p in (stack,server): p.send_signal(signal.SIGINT)
            for p in (stack,server): p.wait(timeout=30)
