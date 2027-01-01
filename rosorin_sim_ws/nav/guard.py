"""One-shot ROSOrin *simulation* motion gate, separate from the research gateway.

Use one namespace per vehicle. Set the simulated driver's command_topic to
guarded_cmd_vel (the gate must be its only publisher). Nav2 publishes cmd_vel.
The local receiver of a real HQ heartbeat must deliver guard/heartbeat (Header)
with the original source stamp on the same clock. Never synthesize it on the car.
The other inputs are scan, odom and tf. A fault after motion begins permanently
latches motion_stop for this model. Start a new model/session to reauthorize.
"""
import os
from math import isfinite, sin, cos

# Engineering test stimuli only, in simulation ns. Heartbeats assumed at 10 Hz.
LIMIT = {'heartbeat': 500_000_000, 'odom': 150_000_000, 'map_tf': 300_000_000,
         'scan': 300_000_000, 'control': 150_000_000}
# The 0.30 m bench setting allowed head-on contact. This wider test zone
# blocks narrow passages and is only used in the independent guard trials.
NEAR_M = .50  # measured from the MS200 origin in all directions


class Gate:
    def __init__(self):
        self.last = {}
        self.active = False
        self.fault = None
        self.when = None
        self.waiting = False
        self.hold = None
        self.reconnect = False
        self.corrected = None

    def trip(self, reason, now):
        if self.active and not self.fault:
            self.fault, self.when = reason, now

    def check(self, now):
        if self.active:
            for key, stamp in self.last.items():
                if not 0 <= now-stamp < LIMIT[key]:
                    self.trip(key, now)

            if (self.corrected is not None and now-self.corrected>=350_000_000
                    and self.hold is None):
                self.hold=now
                self.last.pop('control',None)
            if (self.reconnect and self.hold is None and not self.fault and
                    'heartbeat' in self.last and now-self.last['heartbeat']>=230_000_000):
                self.hold=now
                self.last.pop('control',None)

    def resume(self,now,epoch):
        self.check(now)
        if (self.hold is None or epoch!=self.hold or self.fault
                or 'heartbeat' not in self.last or now-self.last['heartbeat']>=150_000_000):
            return False
        if self.corrected is not None and (self.corrected<=epoch or now-self.corrected>=250_000_000):
            return False
        if any(k not in self.last or not 0<=now-self.last[k]<age
               for k,age in LIMIT.items() if k!='control'):
            return False
        self.hold=None
        return True

    def update(self, key, now, stamp, invalid=None):
        self.check(now)  # a late callback must not hide a gap
        # SLAM Toolbox postdates map->odom by transform_timeout (0.20 s).
        ahead = 220_000_000 if key == 'map_tf' else 20_000_000
        if invalid or not -ahead <= now-stamp < LIMIT[key]:
            self.trip(invalid or key, now)
            self.last.pop(key, None)
            return
        self.last[key] = min(stamp, now)

    def command(self, now, velocity):
        self.check(now)
        if not all(map(isfinite, velocity)):
            self.trip('control', now)
            return False
        if self.fault or self.waiting or self.hold is not None or not any(velocity):
            self.last.pop('control', None)
            return False
        if not all(k in self.last and 0 <= now-self.last[k] < age
                   for k, age in LIMIT.items() if k != 'control'):
            return False
        if self.corrected is not None and not 0<=now-self.corrected<350_000_000:
            return False
        self.active = True
        self.last['control'] = now
        return True


def attach(node, ns='', *, exclusive_passage=False, coordinated=False):
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Header
    from tf2_msgs.msg import TFMessage
    from nav.receipts import valid

    gate = Gate()
    moving = None
    if coordinated and os.getenv('ROSORIN_MOVING_GUARD')=='1':
        from nav.moving_guard import MovingGuard
        moving = MovingGuard(edges=os.getenv('ROSORIN_MOVING_EDGES')=='1')
        node.get_logger().info(f'Moving obstacle hold enabled edges={moving.edges}')
    gate.reconnect=coordinated and os.getenv("ROSORIN_RECONNECT")=="1"
    gate.blocked=False
    mount_yaw=float(os.getenv("ROSORIN_LIDAR_YAW","0"))
    clearance=[float('inf'),float('inf')]
    approach=[float('inf'),float('inf')]
    now = lambda: node.get_clock().now().nanoseconds
    out = node.create_publisher(Twist, ns+'guarded_cmd_vel', 1)
    stop = node.create_publisher(Bool, ns+'motion_stop', 1)

    def sample(key, header, error=None):
        gate.update(key, now(), Time.from_msg(header.stamp).nanoseconds, error)

    def scan(msg):
        error = None
        # This private subscriber uses base-frame angles. The shared scan
        # remains in lidar_frame and SLAM/Nav2 receive the fixed TF instead.
        if mount_yaw:
            msg.angle_min+=mount_yaw
            msg.angle_max+=mount_yaw
        if not valid('scan', msg):
            error = 'invalid_scan'
        elif coordinated:
            clearance[:]=[float('inf'),float('inf')]
            approach[:]=[float('inf'),float('inf')]
            for j,r in enumerate(msg.ranges):
                if not msg.range_min<=r<=NEAR_M:
                    continue
                if r<=.21:
                    error='obstacle'
                    break
                angle=msg.angle_min+j*msg.angle_increment
                if abs(cos(angle))>.15:
                    side=int(cos(angle)<0)
                    approach[side]=min(approach[side],r)
                if abs(r*sin(angle))<=.18:
                    side=int(cos(angle)<0)
                    clearance[side]=min(clearance[side],r)
        elif any(msg.range_min <= r <= NEAR_M and (
                not exclusive_passage or r <= .21 or
                abs(r*sin(msg.angle_min+i*msg.angle_increment)) <= .18)
                for i,r in enumerate(msg.ranges)):
            error = 'obstacle'
        sample('scan', msg.header, error)
        if moving and not error:
            event = moving.observe(msg, Time.from_msg(msg.header.stamp).nanoseconds)
            if event:
                node.get_logger().info(
                    f'Moving hold sim_ns={now()} distance_m={event[0]} speed_mps={event[1]} corridor_s={event[2]}')
            if now()<moving.until and not (moving.spinning and moving.spin_allowed(now())):
                out.publish(Twist())

    def odometry(msg):
        ok = valid('odom', msg)
        sample('odom',msg.header,None if ok else 'invalid_odom')
        if moving and ok:
            moving.odom(msg, Time.from_msg(msg.header.stamp).nanoseconds)

    def transforms(msg):
        for tr in msg.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'):
                sample('map_tf', tr.header, None if valid('map_tf', tr) else 'invalid_tf')

    def command(msg):
        allow = gate.command(now(), (msg.linear.x, msg.linear.y, msg.angular.z))
        if coordinated:
            # A wall behind the car must not prevent its escape. Keep the
            # rotational envelope protected even at zero translational speed.
            side=int(msg.linear.x<0)
            gate.blocked=bool(msg.linear.x and (clearance[side]<=NEAR_M or approach[side]<.26))
            if moving:
                spin=msg.linear.x==msg.linear.y==msg.linear.z==0. and msg.angular.z!=0.
                held=now()<moving.until
                if held and not (spin and moving.spin_allowed(now())):
                    gate.blocked=True
                if held and spin and allow and not gate.blocked and not moving.spinning:
                    node.get_logger().info(f'Moving hold verified pure spin sim_ns={now()}')
                moving.spinning=bool(spin and allow and not gate.blocked)
            if msg.linear.x and approach[side]<.34:
                msg.linear.x=max(-.075,min(.075,msg.linear.x))
            allow=allow and not gate.blocked
        out.publish(msg if allow else Twist())

    def watch():
        gate.check(now())
        if gate.fault or gate.waiting or gate.hold is not None:
            out.publish(Twist())
        if gate.fault:
            stop.publish(Bool(data=True))

    node.create_subscription(Header, ns+'guard/heartbeat', lambda m: sample('heartbeat', m), 1)
    node.create_subscription(Odometry, ns+'odom', odometry, qos_profile_sensor_data)
    node.create_subscription(TFMessage, ns+'tf', transforms, 10)
    node.create_subscription(LaserScan, ns+'scan', scan, qos_profile_sensor_data)
    node.create_subscription(Twist, ns+'cmd_vel', command, 1)
    if coordinated:
        node.create_subscription(Bool, ns+'guard/yield', lambda m:setattr(gate,'waiting',m.data),1)
    if gate.reconnect:
        from std_msgs.msg import Int64
        gate.corrected=0
        def corrected(msg):
            if valid('scan',msg):
                gate.corrected=Time.from_msg(msg.header.stamp).nanoseconds
        node.create_subscription(LaserScan,ns+'scan_corrected',corrected,qos_profile_sensor_data)
        node.create_subscription(Int64,ns+'guard/resume',lambda m:gate.resume(now(),m.data),1)
    node.create_timer(.01, watch)
    return gate


if __name__ == '__main__':
    import json,sys,signal
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'],signal_handler_options=SignalHandlerOptions.NO)
    # Never interrupt a C-to-Python sample conversion with shutdown.
    closing=False
    def close(*_):
        global closing
        closing=True
    signal.signal(signal.SIGINT,close)
    signal.signal(signal.SIGTERM,close)
    fleet=len(sys.argv)>1
    node = rclpy.create_node('sim_motion_gate',namespace=sys.argv[1] if fleet else '/')
    gate=attach(node,coordinated=fleet)
    if fleet:
        pub=node.create_publisher(String,'guard/status',1)
        def report():
            state=[gate.fault,gate.when,gate.waiting,gate.blocked,list(gate.last)]
            if gate.reconnect:
                state.append(gate.hold)
            pub.publish(String(data=json.dumps(state)))
        node.create_timer(.05,report)
    try:
        while not closing:
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
