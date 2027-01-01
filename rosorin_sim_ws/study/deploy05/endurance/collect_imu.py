"""Record already-running raw IMU and wheel messages for isolated filter replay."""
import csv,sys,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

def callback(m,key):
    global start,last
    stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
    if key=='imu_corrected':
        if start is None:start=stamp
        last=stamp
        u=m.angular_velocity; a=m.linear_acceleration
        sample.writerow([stamp,key,u.x,u.y,u.z,a.x,a.y,a.z])
    else:
        u=m.twist.twist
        sample.writerow([stamp,key,u.linear.x,u.linear.y,u.angular.z])

rclpy.init()
node=rclpy.create_node('capture_bias_comparison')
last=start=None
for key,kind in [('imu_corrected',Imu),('odom_raw',Odometry)]:
    node.create_subscription(kind,'/tb1/'+key,lambda m,k=key:callback(m,k),qos_profile_sensor_data)
folder=Path(__file__).parent
with (folder/sys.argv[1]).open('x',buffering=1) as stream:
    sample=csv.writer(stream)
    deadline=time.monotonic()+12
    while start is None or last-start<120*10**9:
        if start is None and time.monotonic()>deadline:
            print(node.get_topic_names_and_types())
            raise TimeoutError('No IMU connection')
        rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node()
rclpy.shutdown()
