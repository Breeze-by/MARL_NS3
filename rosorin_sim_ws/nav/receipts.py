"""Check the simulated ROSOrin sensor and TF streams before a Nav2 test."""
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

TOPICS = {'imu/data_raw': Imu, 'imu_corrected': Imu, 'imu': Imu,
          'odom_raw': Odometry, 'odom': Odometry, 'scan': LaserScan}
DYNAMIC = ('map->odom', 'odom->base_footprint')
STATIC = {'base_footprint->base_link', 'base_link->lidar_frame', 'base_link->imu_link'}
RATES = {'clock':100, 'imu/data_raw':50, 'imu_corrected':50, 'imu':50, 'odom_raw':50,
         'odom':30, 'scan':10, 'odom->base_footprint':30}


def valid_rotation(q):
    return abs(math.hypot(q.x, q.y, q.z, q.w) - 1) < 1e-3


def valid(name, msg):
    if isinstance(msg, Imu):
        a, w = msg.linear_acceleration, msg.angular_velocity
        return (msg.header.frame_id == 'imu_link'
                and all(math.isfinite(x) for x in (a.x, a.y, a.z, w.x, w.y, w.z))
                and (name != 'imu' or valid_rotation(msg.orientation))
                and (name != 'imu_corrected' or msg.orientation_covariance[0] == -1))
    if isinstance(msg, Odometry):
        p, v = msg.pose.pose, msg.twist.twist
        return (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_footprint'
                and valid_rotation(p.orientation) and all(math.isfinite(x) for x in
                     (p.position.x, p.position.y, v.linear.x, v.linear.y, v.angular.z)))
    if isinstance(msg, LaserScan):
        return (msg.header.frame_id == 'lidar_frame' and len(msg.ranges) == 450
                and any(msg.range_min <= d <= msg.range_max for d in msg.ranges))
    p = msg.transform.translation
    return valid_rotation(msg.transform.rotation) and all(math.isfinite(x) for x in (p.x,p.y,p.z))


def main():
    rclpy.init()
    node = rclpy.create_node('check_localization', namespace='/tb1')
    streams = {k:[] for k in (*TOPICS,*DYNAMIC,'clock')}
    static, invalid = set(), set()
    last = {}

    def record(name, msg):
        stamp = msg.header.stamp
        streams[name].append(stamp.sec + 1e-9*stamp.nanosec)
        last[name] = msg
        if not valid(name, msg):
            invalid.add(name)

    def transforms(msg, fixed):
        for tr in msg.transforms:
            edge = tr.header.frame_id + '->' + tr.child_frame_id
            if fixed and edge in STATIC and valid(edge, tr):
                static.add(edge)
            if not fixed and edge in DYNAMIC:
                record(edge, tr)

    node.create_subscription(Clock, '/clock',
        lambda m: streams['clock'].append(m.clock.sec + m.clock.nanosec*1e-9), qos_profile_sensor_data)
    for name, kind in TOPICS.items():
        node.create_subscription(kind, name, lambda msg,k=name: record(k,msg), qos_profile_sensor_data)
    node.create_subscription(TFMessage, 'tf', lambda m:transforms(m,False), 100)
    node.create_subscription(TFMessage, 'tf_static', lambda m:transforms(m,True),
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    deadline = time.monotonic() + 18
    def ready():
        return static == STATIC and all(t and t[-1]-t[0] >= 2 for t in streams.values())

    while time.monotonic() < deadline and not ready():
        rclpy.spin_once(node, timeout_sec=.1)
    result = dict(namespace='/tb1', passed=ready() and not invalid,
                  static_tf=sorted(static), missing_static_tf=sorted(STATIC-static),
                  invalid=sorted(invalid), streams={})
    for name,t in streams.items():
        hz = (len(t)-1)/(t[-1]-t[0]) if len(t)>1 and t[-1]>t[0] else None
        if name in RATES and (hz is None or abs(hz-RATES[name]) > RATES[name]*.10):
            result['passed'] = False
            result['invalid'].append(name+' frequency')
        result['streams'][name] = dict(samples=len(t), first_sim_s=t[0] if t else None,
                                     last_sim_s=t[-1] if t else None, hz=hz)
    if 'scan' in last:
        scan = last['scan']
        result['streams']['scan'].update(points=len(scan.ranges), range_min=scan.range_min,
            range_max=scan.range_max, finite_returns=sum(map(math.isfinite,scan.ranges)))
    Path(sys.argv[1]).write_text(json.dumps(result, indent=2)+'\n')
    node.destroy_node()
    rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(f'Incomplete ROSOrin localization streams: {result}')


if __name__ == '__main__':
    main()
