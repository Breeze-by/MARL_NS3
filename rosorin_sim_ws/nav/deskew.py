"""ROSOrin MS200 deskew for SLAM only. Run one process per car:
python3 -B -m nav.deskew --ros-args -r __ns:=/tb1 -p use_sim_time:=true

Relative topics: scan and filtered odom -> scan_corrected. The vehicle's
collision monitor and local obstacle layer must keep their original scan.
"""
from bisect import bisect_right
from collections import deque
import math
import os
import json
import signal

import numpy as np


# Pose of lidar origin in the base. Rotate beams separately about this origin.
MOUNT_YAW=float(os.getenv('ROSORIN_LIDAR_YAW','0'))
LASER = complex(-.00519+.011476, .000028+.00007415)
TIMES = np.arange(10)*10_000_000
MAX_AGE = 200_000_000  # same horizon as SLAM's configured TF timeout
# The plugin publishes ROS angles counterclockwise but samples 0,449,448,...
SECTOR = (-np.arange(450) % 450)//45


def project(ranges, angle_min, increment, rmin, rmax, poses):
    """Reproject physical returns from ten base poses into the first laser frame."""
    d = np.asarray(ranges)
    valid = np.flatnonzero(np.isfinite(d) & (d>=rmin) & (d<=rmax))
    x,y,yaw = np.asarray(poses).T
    rot = np.exp(1j*yaw)
    center = x + 1j*y + rot*LASER
    if MOUNT_YAW:
        rot*=np.exp(1j*MOUNT_YAW)
    k = SECTOR[valid]
    point = d[valid]*np.exp(1j*(angle_min+increment*valid))
    local = (center[k]-center[0]+rot[k]*point)*rot[0].conjugate()
    bins = np.rint((np.angle(local)-angle_min)/increment).astype(int)%450
    distance = np.abs(local)
    inside = (distance>=rmin) & (distance<=rmax)
    # No angular interpolation. Keep the frontmost real return in each bin.
    result = np.full(450,np.inf,dtype=np.float32)
    np.minimum.at(result,bins[inside],distance[inside])
    return result.tolist()


def interpolate(history, start):
    """Require observed brackets at both ends and reject gaps over 80 ms."""
    t,x,y,a = np.asarray(history).T
    relative = t-start
    i = bisect_right(relative,0)-1
    j = int(np.searchsorted(relative,TIMES[-1]))
    if i<0 or j==len(t) or np.diff(t[i:j+1]).max()>80_000_000:
        return None
    return np.column_stack([np.interp(TIMES,relative,v) for v in (x,y,np.unwrap(a))])


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from nav.receipts import valid

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('ms200_deskew')
    pub = node.create_publisher(LaserScan,'scan_corrected',10)
    history = deque(maxlen=40)
    pending = deque()
    stats = dict(received=0, published=0, expired=0, unbracketed=0, invalid=0,
                 max_age_ns=0, valid_rays_in=0, valid_rays_out=0)
    closing = False

    def close(*_):
        nonlocal closing
        closing = True

    def stamp(msg):
        s = msg.header.stamp
        return s.sec*10**9+s.nanosec

    def process():
        while pending:
            scan = pending[0]
            start = stamp(scan)
            age = node.get_clock().now().nanoseconds-start
            if age>=MAX_AGE:
                pending.popleft()
                stats['expired']+=1
                continue
            if not history or start+TIMES[-1]>history[-1][0] or age<TIMES[-1]:
                break
            pending.popleft()
            poses = interpolate(history,start)
            if poses is None:
                stats['unbracketed']+=1
                continue
            stats['valid_rays_in']+=int(np.isfinite(scan.ranges).sum())
            scan.ranges = project(scan.ranges,scan.angle_min,scan.angle_increment,
                                  scan.range_min,scan.range_max,poses)
            scan.time_increment = 0.
            scan.intensities = []
            pub.publish(scan)
            if (os.getenv('ROSORIN_SHARED_TURN')=='1' and 'first_matching_subscriber_ns' not in stats
                    and pub.get_subscription_count()):
                stats['first_matching_subscriber_ns']=node.get_clock().now().nanoseconds
            stats['published']+=1
            stats['valid_rays_out']+=int(np.isfinite(scan.ranges).sum())
            stats['max_age_ns']=max(stats['max_age_ns'],age)

    def odom(msg):
        if not valid('odom',msg) or (history and stamp(msg)<=history[-1][0]):
            return
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        a = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        history.append((stamp(msg),p.x,p.y,a))
        process()

    def receive(msg):
        stats['received']+=1
        if valid('scan',msg) and math.isclose(msg.angle_increment,2*math.pi/450,rel_tol=2e-6):
            pending.append(msg)
            process()
        else:
            stats['invalid']+=1

    node.create_subscription(Odometry,'odom',odom,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'scan',receive,qos_profile_sensor_data)
    node.create_timer(.02,process)
    signal.signal(signal.SIGINT,close)
    signal.signal(signal.SIGTERM,close)
    try:
        while not closing:
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        print(json.dumps(dict(node=node.get_fully_qualified_name(),pending=len(pending),**stats)),flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
