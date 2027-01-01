"""Passive observation of raw gyro, complementary-filter yaw and EKF outputs."""
import csv
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

folder=Path(__file__).parent/sys.argv[1]
rclpy.init()
node=rclpy.create_node('endurance_imu_read_only',namespace='/tb1')
first=last=None

def callback(msg,topic):
    global first,last
    t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    if topic=='imu':
        if first is None:first=t
        last=t
    if isinstance(msg,Imu):
        q=msg.orientation
        speed=msg.angular_velocity.z
    else:
        q=msg.pose.pose.orientation
        speed=msg.twist.twist.angular.z
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)) if topic!='imu_corrected' else None
    writer.writerow([t,topic,speed,yaw])

for key,kind in [('imu_corrected',Imu),('imu',Imu),('odom',Odometry),('odom_raw',Odometry)]:
    node.create_subscription(kind,key,lambda m,k=key:callback(m,k),qos_profile_sensor_data)
deadline=time.monotonic()+180
with (folder/'imu-observer.csv').open('x',buffering=1) as stream:
    writer=csv.writer(stream)
    writer.writerow(['sim_ns','topic','wz','yaw'])
    while first is None or last-first<120*10**9:
        if time.monotonic()>deadline:raise TimeoutError((first,last))
        rclpy.spin_once(node,timeout_sec=.2)
node.destroy_node()
rclpy.shutdown()
