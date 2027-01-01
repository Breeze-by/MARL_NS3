"""Read-only fleet scoring process. Run python3 -m nav.vehicle_observer OUT.

ModelStates has no header. Tag each receipt with the last observed /clock and
keep every sample, including duplicate tags, without interpolation or control.
"""
import json
import math
from pathlib import Path
import signal
import sys

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock

from drive.check import read_pose


def main(out):
    closing = False
    stamp = None
    track = []

    def close(*_):
        nonlocal closing
        closing = True

    def clock(msg):
        nonlocal stamp
        stamp = msg.clock.sec * 10**9 + msg.clock.nanosec

    def observe(msg):
        if stamp is None:
            return
        poses = []
        for robot in ('tb1', 'tb2', 'tb3'):
            i = msg.name.index(robot)
            v = msg.twist[i].linear
            poses.append([*read_pose(msg.pose[i]), math.hypot(v.x, v.y)])
        track.append([stamp, poses])

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('vehicle_observer', enable_rosout=False,
                             start_parameter_services=False)
    node.create_subscription(Clock, '/clock', clock,
        QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(ModelStates, '/model_states', observe, 25)
    try:
        while not closing:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        with (out/'physical.json').open('x') as f:
            json.dump(track, f, separators=(',', ':'), allow_nan=False)
        gaps = [b[0]-a[0] for a,b in zip(track,track[1:])]
        print(json.dumps(dict(samples=len(track), max_gap_ns=max(gaps, default=None),
                              repeated_stamps=gaps.count(0))), flush=True)


if __name__ == '__main__':
    main(Path(sys.argv[1]))
