"""Inject a single simulated MS200 impairment upstream of both SLAM and Nav2."""
from collections import deque
import random
import signal
import sys

import rclpy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan


def main(mode):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'],
               signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('scan_trial', namespace='/tb1')
    pub = node.create_publisher(LaserScan,'scan',10)
    pending = deque()
    rng = random.Random(1391281982)
    now = lambda: node.get_clock().now().nanoseconds

    def receive(scan):
        if mode=='sparse':
            for i in rng.sample(range(len(scan.ranges)),len(scan.ranges)//5):
                scan.ranges[i] = float('inf')
            pub.publish(scan)
        else:
            pending.append((now()+100_000_000,scan))

    def release():
        while pending and pending[0][0]<=now():
            _, scan = pending.popleft()
            pub.publish(scan)
            print(now(), Time.from_msg(scan.header.stamp).nanoseconds, flush=True)

    node.create_subscription(LaserScan,'scan_source',receive,10)
    node.create_timer(.005,release)
    closing = False
    def close(*_):
        nonlocal closing
        closing = True
    signal.signal(signal.SIGINT,close)
    try:
        while not closing:
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main(sys.argv[1])
