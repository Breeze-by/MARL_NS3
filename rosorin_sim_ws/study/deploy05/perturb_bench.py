"""Independent Gazebo sensor/actuator bench. Not a fleet controller.

ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:11589 ./ros.sh xvfb-run -a python3 -m study.deploy05.perturb_bench
"""
import json
import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

import rclpy
from gazebo_msgs.msg import ModelStates, ContactsState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64MultiArray
from drive.model import model
from nav.control.ms200_sector import apply
from nav.room import box
from study.deploy05.perturb import perturb_car
from study.deploy05.dynamic_fixture import install

# The extra probe is a proposal for a new sensor. Its downward ray sees
# nominal level ground at about .256 m. It is absent from the fleet model.
PROBE = """<sensor name="ground_probe" type="ray">
  <pose>.115 0 .105 0 .5235987756 0</pose><always_on>true</always_on><update_rate>30</update_rate>
  <ray><scan><horizontal><samples>3</samples><resolution>1</resolution><min_angle>-.01</min_angle>
  <max_angle>.01</max_angle></horizontal></scan><range><min>.015</min><max>1.</max>
  <resolution>.001</resolution></range></ray>
  <plugin name="ground_probe" filename="libgazebo_ros_ray_sensor.so">
  <ros><namespace>/{name}</namespace><remapping>~/out:=ground_range</remapping></ros>
  <frame_name>ground_probe</frame_name><output_type>sensor_msgs/LaserScan</output_type>
  </plugin></sensor>"""


def build(out):
    root = ET.fromstring('<sdf version="1.6"><world name="guard"><physics type="ode" name="ode">'
        '<max_step_size>.001</max_step_size><real_time_update_rate>500</real_time_update_rate>'
        '<ode><solver><type>quick</type><sor>.9</sor></solver></ode></physics>'
        '<plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>'
        '</world></sdf>')
    w = root.find('world')
    record={}
    for name,y,profile in [('tb1',2,'mild'),('tb2',0,'rough'),('tb3',-2,'mild')]:
        end = .68 if name=='tb2' else 2.
        w.append(ET.fromstring(box('lane_'+name,f'{(end-2)/2} {y} -.05',f'{end+2} 1.9 .1')))
        robot=ET.fromstring(model(name,pose=f'0 {y} .01 0 0 0'))
        apply(robot.find(".//sensor[@name='ms200']"),731)
        driver=robot.find("plugin[@name='rosorin_drive']")
        driver.set('filename','/media/drive/parking-build/build/librosorin_drive.so')
        if name!='tb3':
            robot.find("link[@name='base_link']").append(ET.fromstring(PROBE.format(name=name)))
        record[name]=dict(profile=profile,**perturb_car(robot,profile,731))
        w.append(robot)
    w.append(ET.fromstring(box('low_box','.75 2 .03','.14 .5 .06')))
    w.append(ET.fromstring(box('distant_wall','1.9 0 .45','.12 6 .9')))
    from types import SimpleNamespace
    install(w,out,SimpleNamespace(map='x',profile='dynamic'))
    panel=w.find("model[@name='sliding_panel']")
    panel.find('pose').text='.76 -2.65 .4 0 0 0'
    for tag,v in [('dy',1.30),('period_s',4.8),('begin_s',2.)]:
        panel.find('plugin/'+tag).text=str(v)
    (out/'params.json').write_text(json.dumps(record,indent=2))
    ET.ElementTree(root).write(out/'scene.world',encoding='unicode')


def test(out):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('blind_zone_bench')
    now=lambda:node.get_clock().now().nanoseconds/1e9
    sensors,cmd,lock,hit,contacts,poses,progress={}, {}, {}, {}, [], {}, []
    def state(msg):
        for i,name in enumerate(msg.name):
            if name in sensors or name=='sliding_panel':
                p=msg.pose[i].position
                poses[name]=(p.x,p.y,msg.twist[i].linear.x)
        progress.append([now(),poses.copy()])
    node.create_subscription(ModelStates,'/model_states',state,qos_profile_sensor_data)
    for name in ('tb1','tb2','tb3'):
        s=sensors[name]={}
        ns='/'+name+'/'
        cmd[name]=node.create_publisher(Twist,ns+'cmd_vel',1)
        lock[name]=node.create_publisher(Bool,ns+'motion_stop',1)
        node.create_subscription(Float64MultiArray,ns+'drive_diagnostics',lambda m,d=s:d.update(drive=list(m.data)),10)
        node.create_subscription(Odometry,ns+'odom',lambda m,d=s:d.update(odom=m.pose.pose.position.x),10)
        node.create_subscription(ContactsState,ns+'contacts',lambda m,k=name:contacts.extend(
            (now(),k,x.collision2_name) for x in m.states),qos_profile_sensor_data)
        node.create_subscription(LaserScan,ns+'scan',lambda m,d=s:d.update(
            front=min(m.ranges[:32]+m.ranges[-31:]),scan_time=now()),qos_profile_sensor_data)
        if name!='tb3':
            node.create_subscription(LaserScan,ns+'ground_range',lambda m,d=s:d.update(
                ground=m.ranges[1],ground_time=now()),qos_profile_sensor_data)

    def control():
        t=now()
        for k,d in sensors.items():
            if t<1.:continue
            if k=='tb3':
                stop=d['front']<.36
            else:
                stop=not .20<=d['ground']<=.31
            if stop and k not in hit:
                hit[k]=dict(t=t,front_m=d['front'],ground_m=d.get('ground') if math.isfinite(
                    d.get('ground',math.inf)) else None, range_lost=not math.isfinite(d.get('ground',0)))
            if k in hit or t>=4.4 or contacts:
                lock[k].publish(Bool(data=True))
            else:
                v=Twist()
                v.linear.x=.2
                cmd[k].publish(v)
    node.create_timer(.02,control)
    deadline=time.monotonic()+30
    while now()<5.1:
        if time.monotonic()>deadline:
            raise TimeoutError(sensors)
        rclpy.spin_once(node,timeout_sec=.1)
    for name,d in sensors.items():
        print(name,d,flush=True)
        if name in hit:
            hit[name].update(final_x=poses[name][0],final_v=poses[name][2],latched=d['drive'][14],
                             odom_x=d['odom'])
    report=dict(events=hit,contacts=contacts)
    report['passed']=not contacts and len(hit)==3 and all(
        .2<e['final_x']<.535 and abs(e['final_v'])<.005 and e['latched'] for e in hit.values()) and (
        hit['tb1']['ground_m']<.20 and hit['tb2']['range_lost'] and
        hit['tb1']['front_m']>.6 and hit['tb2']['front_m']>.6 and hit['tb3']['front_m']<.36)
    print(report,flush=True)
    (out/'trace.json').write_text(json.dumps(progress))
    (out/'results.json').write_text(json.dumps(report,indent=2))
    node.destroy_node()
    rclpy.shutdown()
    if not report['passed']:
        raise SystemExit(1)


if __name__=='__main__':
    out=Path(tempfile.mkdtemp(prefix='bench.',dir=Path(__file__).parent/'perturb_build'))
    print(out,flush=True)
    build(out)
    with (out/'gazebo.log').open('w') as f:
        server=subprocess.Popen(['gzserver','--seed','731','-s','libgazebo_ros_init.so',
          '--verbose',str(out/'scene.world'),'--ros-args','--params-file','/media/nav/clock.yaml','--'],
          stdout=f,stderr=f)
        try:
            test(out)
        finally:
            server.send_signal(signal.SIGINT)
            status=server.wait(timeout=15)
            (out/'server.exit').write_text(str(status)+'\n')
            if status:
                raise RuntimeError(f'Gazebo exit {status}')
