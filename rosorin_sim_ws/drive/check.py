"""Single-vehicle Gazebo qualification. Model states are recorded only here as an independent reference."""
import math
import statistics
from pathlib import Path
import subprocess
import signal
import time
import tempfile
import rclpy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates, ContactsState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu, JointState
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool, Float64MultiArray
from drive.model import model, WHEELS

world = """<sdf version="1.6"><world name="default">
<physics name="ode" type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>250</real_time_update_rate></physics>
<model name="ground"><static>true</static><link name="link"><collision name="ground">
<geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
</collision></link></model>
<model name="wall"><static>true</static><pose>2 0 .5 0 0 0</pose><link name="link">
<collision name="wall"><geometry><box><size>.1 4 1</size></box></geometry></collision>
<visual name="wall"><geometry><box><size>.1 4 1</size></box></geometry></visual></link></model>
<model name="rear"><static>true</static><pose>-4 0 .5 0 0 0</pose><link name="link">
<collision name="rear"><geometry><box><size>.1 4 1</size></box></geometry></collision></link></model>
<model name="left"><static>true</static><pose>0 3 .5 0 0 0</pose><link name="link">
<collision name="left"><geometry><box><size>3 .1 1</size></box></geometry></collision></link></model>
<plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>
</world></sdf>"""


def read_pose(p):
    q = p.orientation
    return p.position.x, p.position.y, math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y))


def verify():
    rclpy.init()
    node=rclpy.create_node('check')
    latest={}
    ground=set()
    def contact(wheel, msg):
        for state in msg.states:
            names=(state.collision1_name,state.collision2_name)
            if any('ground::' in name for name in names) and any(wheel+'_collision' in name for name in names):
                ground.add(wheel)
    for wheel in WHEELS:
        node.create_subscription(ContactsState, '/tb1/wheel_contacts/'+wheel,
                                 lambda msg,w=wheel:contact(w,msg),rclpy.qos.qos_profile_sensor_data)
    stamps={}
    def received(k,msg):
        latest[k]=msg
        if k in ('scan','odom','imu'):
            t=msg.header.stamp
            stamps.setdefault(k,[]).append(t.sec+1e-9*t.nanosec)
    for topic, kind in [('drive_diagnostics',Float64MultiArray), ('odom',Odometry), ('tf',TFMessage),('imu',Imu),('scan',LaserScan),
                        ('scan_raw',LaserScan),('joint_states',JointState),('/model_states',ModelStates)]:
        node.create_subscription(kind,topic if topic.startswith('/') else '/tb1/'+topic,
                                 lambda m,k=topic: received(k,m),10 if topic in ('odom','tf','scan') else 1 if topic=='/model_states' else rclpy.qos.qos_profile_sensor_data)
    stop=node.create_publisher(Bool,'/tb1/motion_stop',1)
    pub=node.create_publisher(Twist,'/tb1/cmd_vel',10)

    def wait_until(done):
        deadline=time.monotonic()+30
        while not done():
            if time.monotonic()>deadline:
                raise RuntimeError(f'timeout. topics received: {list(latest)}')
            rclpy.spin_once(node,timeout_sec=0.1)

    def stamp():
        s=latest['odom'].header.stamp
        return s.sec+s.nanosec*1e-9

    def sample():
        m=latest['/model_states']
        return read_pose(m.pose[m.name.index('tb1')]),read_pose(latest['odom'].pose.pose)

    def command(x,y,w,seconds):
        cmd=Twist()
        cmd.linear.x,cmd.linear.y,cmd.angular.z=map(float,(x,y,w))
        until=stamp()+seconds
        while stamp()<until:
            pub.publish(cmd)
            next_time=stamp()+0.05
            wait_until(lambda:stamp()>=next_time)

    wait_until(lambda:len(latest)==8 and 'tb1' in latest['/model_states'].name and pub.get_subscription_count())
    stamps.clear()
    ground.clear()
    before=stamp()
    command(0,0,0,1.2)
    span=stamp()-before
    print('wheel-ground contacts',sorted(ground),flush=True)
    assert ground==set(WHEELS)
    for key,rate in [('scan',10),('odom',50),('imu',50)]:
        times=stamps[key]
        hz=(len(times)-1)/(times[-1]-times[0])
        print(key, round(hz,2),'Hz',len(times),'samples',flush=True)
        assert len(times)>=math.floor(span*rate)-1
        assert abs(hz-rate)<rate*.1
        assert all(0 < b-a < 1.6/rate for a,b in zip(times,times[1:])), times
    scan=latest['scan']
    print('frames',scan.header.frame_id,latest['imu'].header.frame_id, latest['tf'].transforms[0].child_frame_id)
    assert scan.header.frame_id=='lidar_frame' and latest['imu'].header.frame_id=='imu_link'
    assert len(scan.ranges)==len(latest['scan_raw'].ranges)==450
    print('MS200 angle limits', scan.angle_min, scan.angle_max, math.degrees(scan.angle_max), flush=True)
    assert scan.angle_min == 0 and abs(scan.angle_max-math.radians(359.2))<5e-6  # SDF rounds to 6 significant digits
    assert abs(math.degrees(scan.angle_increment)-.8)<1e-5
    assert math.isclose(scan.range_min,.03,abs_tol=1e-6) and scan.range_max==12
    assert abs(scan.time_increment*4500-1)<1e-5
    print('MS200',len(scan.ranges),'rays',round(math.degrees(scan.angle_increment),3),'deg',flush=True)
    for angle,expected in [(0,1.944),(90,2.95),(-180,3.956),(-90,math.inf)]:
        index=round((math.radians(angle)-scan.angle_min)/scan.angle_increment)
        measured=statistics.median(scan.ranges[(index+j)%450] for j in range(-2,3))
        print(angle,measured,'expected',expected,flush=True)
        assert math.isclose(measured,expected,abs_tol=.05)
    print('wheels', latest['joint_states'].name)
    print('test | physics x,y,yaw | encoders x,y,yaw')
    for label,v in [('forward',(.16,0,0)), ('lateral',(0,.16,0)), ('rotate',(0,0,.6))]:
        start=sample()
        command(*v,1.5)
        if label=='rotate':
            assert abs(latest['drive_diagnostics'].data[4]-.5)<1e-6
        command(0,0,0,.6)
        end=sample()
        truth, estimate = [tuple(round(b-a,4) for a,b in zip(p,q)) for p,q in zip(start,end)]
        print(label,truth,estimate,flush=True)
        axis = v.index(max(v))
        assert truth[axis] > (.55 if axis==2 else .18)
        assert math.dist(truth[:2],estimate[:2]) < .04 and abs(truth[2]-estimate[2]) < .10
    command(0,.12,0,.4)
    t=stamp()
    wait_until(lambda:stamp()>t+.5)
    d=latest['drive_diagnostics'].data
    assert len(d)==15 and d[14]==0 and abs(latest['odom'].twist.twist.linear.y)<.01, d
    print('lateral watchdog OK')
    command(.1,.1,.2,.4)
    stop.publish(Bool(data=True))
    wait_until(lambda:latest['drive_diagnostics'].data[14]==1)
    seq=latest['drive_diagnostics'].data[1]
    stop.publish(Bool(data=False))
    command(.1,.1,.2,.4)
    command(0,.1,0,.4)
    d=latest['drive_diagnostics'].data
    assert d[1]==seq and d[14]==1 and max(map(abs,d[3:13]))<.01, d
    assert max(map(abs,latest['joint_states'].velocity))<.1
    print('motion_stop latch OK',list(d))
    intervals = [round((b-a)*1e9) for a,b in zip(stamps['scan'], stamps['scan'][1:])]
    print('MS200 full bench intervals (ns)',len(intervals),min(intervals),max(intervals))
    assert all(dt == 100_000_000 for dt in intervals)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)
        (path/'test.world').write_text(world)
        (path/'robot.sdf').write_text('<sdf version="1.6">'+model(dynamic_ns=True)+'</sdf>')
        server=subprocess.Popen(['gzserver','--verbose','-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(path/'test.world'),'--ros-args','--params-file','/media/nav/clock.yaml','--'])
        try:
            subprocess.run(['ros2','run','gazebo_ros','spawn_entity.py','-file',str(path/'robot.sdf'),'-entity','tb1','-robot_namespace','/tb1'],check=True,timeout=25)
            verify()
        finally:
            server.send_signal(signal.SIGINT)
            server.wait(timeout=10)
