"""Optional low front ray fan in the independent ROSORIN motion-gate fixture.
Run with ROS_DOMAIN_ID=90 GAZEBO_MASTER_URI=http://127.0.0.1:11490 ./ros.sh xvfb-run -a python3 -m nav.low_bench
"""
import json
from math import isnan
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from unittest.mock import patch
from xml.etree import ElementTree as ET

import rclpy
from gazebo_msgs.msg import ContactsState, ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist, TransformStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, Header
from tf2_msgs.msg import TFMessage

from nav import guard, guard_bench

LANES = {'clear': -2, 'missing': 0, 'obstacle': 2, 'low': 3}
LOW_TIMEOUT_NS = 200_000_000
LOW_STOP_M = .30


def world():
    with patch.object(guard_bench,'LANES',LANES):
        scene = ET.fromstring(guard_bench.world())
    for name in LANES:
        # 4 cm above the floor, just ahead of the front edge. This sensor
        # exists only in the fixture. Do not change the standard MS200 model.
        link = scene.find(f"world/model[@name='{name}']/link[@name='base_link']")
        link.append(ET.fromstring(f"""
          <sensor type="ray" name="low_ray">
            <pose>.149 0 .017 0 0 0</pose><always_on>true</always_on><update_rate>20</update_rate>
            <ray><scan><horizontal><samples>61</samples><resolution>1</resolution>
            <min_angle>-.785398</min_angle><max_angle>.785398</max_angle></horizontal></scan>
            <range><min>.01</min><max>1.</max><resolution>.001</resolution></range></ray>
            <plugin name="low_scan" filename="libgazebo_ros_ray_sensor.so">
              <ros><namespace>/{name}</namespace><remapping>~/out:=low_scan</remapping></ros>
              <output_type>sensor_msgs/LaserScan</output_type><frame_name>low_ray</frame_name>
            </plugin>
          </sensor>"""))
    return ET.tostring(scene,encoding='unicode')


def trial(out):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node = rclpy.create_node('low_ray_trial')
    now = lambda: node.get_clock().now().nanoseconds
    gates, inputs, pose, latch = {}, {}, {}, {}
    frames = {k:0 for k in LANES}
    contacts, samples, beams = [], [], []
    move = node.create_client(SetEntityState, '/set_entity_state')
    driving = outage = False

    def receive(key, msg):
        if outage and key=='missing':
            return
        t = Time.from_msg(msg.header.stamp).nanoseconds
        valid = len(msg.ranges)==61 and all(not isnan(v) and v>=msg.range_min for v in msg.ranges)
        dist = min(msg.ranges,default=float('inf'))
        error = 'invalid_low_scan' if not valid else 'low_obstacle' if dist<=LOW_STOP_M else None
        gates[key].update('low_scan', now(), t, error)
        beams.append([key,t,dist if dist<msg.range_max else None])

    def observe(msg):
        for k,p,v in zip(msg.name,msg.pose,msg.twist):
            if k in LANES:
                pose[k] = [p.position.x,v.linear.x]
        if len(pose)==len(LANES):
            samples.append([now(),pose.copy(),latch.copy()])

    def contact(k,msg):
        frames[k]+=1
        if msg.states:
            contacts.append([k,now(),msg.states[0].collision2_name])

    def command():
        h=Header(stamp=node.get_clock().now().to_msg())
        tr=TransformStamped(header=Header(stamp=h.stamp,frame_id='map'),child_frame_id='odom')
        tr.transform.rotation.w=1.
        cmd=Twist()
        cmd.linear.x=.20 if driving else 0.
        for beat,tf,vel in inputs.values():
            beat.publish(h)
            tf.publish(TFMessage(transforms=[tr]))
            vel.publish(cmd)

    def wait(done):
        deadline=time.monotonic()+35
        while not done():
            if time.monotonic()>deadline:
                raise TimeoutError([(k,g.last,g.fault) for k,g in gates.items()])
            rclpy.spin_once(node, timeout_sec=.1)

    node.create_subscription(ModelStates,'/model_states',observe,qos_profile_sensor_data)
    for k in LANES:
        ns='/'+k+'/'
        gates[k] = guard.attach(node,ns)
        inputs[k]=[node.create_publisher(m,ns+topic,1) for m,topic in (
            (Header,'guard/heartbeat'),(TFMessage,'tf'),(Twist,'cmd_vel'))]
        node.create_subscription(LaserScan,ns+'low_scan',lambda m,key=k:receive(key,m),qos_profile_sensor_data)
        node.create_subscription(ContactsState,ns+'contacts',lambda m,key=k:contact(key,m),qos_profile_sensor_data)
        node.create_subscription(Float64MultiArray,ns+'drive_diagnostics',
            lambda m,key=k:latch.update({key:m.data[14]}),qos_profile_sensor_data)
    node.create_timer(.05, command)
    wait(lambda: len(pose)==len(latch)==4 and all(frames.values()) and move.service_is_ready()
         and all(len(g.last)==5 for g in gates.values()) and now()>1_000_000_000)
    driving=True
    start=now()
    wait(lambda: now()-start>=1_000_000_000)
    outage=True
    fault_at=now()
    initial=pose.copy()
    requests=[]
    for name,y,z in [('low_box',3.,.03),('high_box',2.,.15)]:
        req=SetEntityState.Request()
        req.state.name=name
        p=req.state.pose
        p.position.x,p.position.y,p.position.z,p.orientation.w=.45,y,z,1.
        requests.append(move.call_async(req))
    wait(lambda: now()-fault_at>=1_000_000_000)
    outage=False
    restored=pose.copy()
    wait(lambda: now()-fault_at>=2_000_000_000)
    driving=False
    wait(lambda: now()-fault_at>=2_500_000_000)
    results={}
    for k,g in gates.items():
        distances=[x for key,t,x in beams if key==k and t>=fault_at and x is not None]
        passed=initial[k][1]>.15 and abs(pose[k][1])<.005
        if k=='clear':
            passed &= not g.fault and latch[k]==0 and pose[k][0]-initial[k][0]>.35
        else:
            passed &= latch[k]==1 and abs(pose[k][0]-restored[k][0])<.003
            reasons={'low':('low_obstacle',),'obstacle':('low_obstacle','obstacle'),'missing':('low_scan',)}
            passed &= g.fault in reasons[k] and 0<=g.when-fault_at<=LOW_TIMEOUT_NS+20_000_000
            if k=='missing':
                passed &= any(key==k and t>fault_at+1_000_000_000 for key,t,_ in beams)
            else:
                passed &= bool(distances) and min(distances)<=LOW_STOP_M
        results[k]=dict(passed=passed,reason=g.fault,latched=latch[k],initial=initial[k],end=pose[k],
            extra_m=pose[k][0]-initial[k][0],contact_frames=frames[k],min_low_range=min(distances,default=None),
            fault_after_s=(g.when-fault_at)*1e-9 if g.when else None)
    ok=not contacts and all(f.done() and f.result().success for f in requests) and all(r['passed'] for r in results.values())
    report=dict(passed=ok,start_ns=start,cut_ns=fault_at,contacts=contacts,lanes=results)
    (out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
    (out/'samples.json').write_text(json.dumps(dict(t_xv_latch=samples,lane_stamp_min=beams)))
    print(report,flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return ok


if __name__=='__main__':
    out=Path(tempfile.mkdtemp(prefix='low.',dir='/media/nav'))
    print(out,flush=True)
    sdf=out/'scene.world'
    sdf.write_text(world())
    with (out/'gazebo.log').open('w') as stream:
        gz=subprocess.Popen(['gzserver','--verbose','--seed','41083','-s','libgazebo_ros_init.so',
            str(sdf),'--ros-args','--params-file','/media/nav/clock.yaml','--'],stdout=stream,stderr=stream)
        try:
            with patch.dict(guard.LIMIT,low_scan=LOW_TIMEOUT_NS):
                passed=trial(out)
        finally:
            gz.send_signal(signal.SIGINT)
            status=gz.wait(timeout=15)
            (out/'exit.log').write_text(f'gzserver {status}\n')
    if status or not passed:
        raise SystemExit(1)
