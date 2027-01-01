"""Single stationary Gazebo exposure. No controller, odometry or pose observer.
From rosorin_sim_ws:
ROS_DOMAIN_ID=89 GAZEBO_MASTER_URI=http://127.0.0.1:11589 ./ros.sh xvfb-run -a python3 -B -m study.deploy05.calibration.bench
"""
import csv
import signal
import subprocess
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

from drive.model import model
from nav.control.ms200_sector import apply
from nav.room import box
from study.deploy05.perturb import perturb_car

SEED = 1391281982
CARS = ('tb1','tb2','tb3')


def fixture():
    root = ET.fromstring('<sdf version="1.6"><world name="squares">'
                         '<physics type="ode" name="ode"><max_step_size>.001</max_step_size>'
                         '<real_time_update_rate>500</real_time_update_rate></physics></world></sdf>')
    world = root.find('world')
    for name,y in zip(CARS,(-4,0,4)):
        # Four straight interior faces, each 1.50 m from the axle origin.
        for sign in (-1,1):
            world.append(ET.fromstring(box(name+'_x'+str(sign),f'{sign*1.55} {y} .4','.1 3.2 .8')))
            world.append(ET.fromstring(box(name+'_y'+str(sign),f'0 {y+sign*1.55} .4','3 .1 .8')))
        vehicle = ET.fromstring(model(name,pose=f'0 {y} 0 0 0 0',use_ekf=True))
        apply(vehicle.find(".//sensor[@name='ms200']"), SEED)
        perturb_car(vehicle,'angle',SEED)
        ET.SubElement(vehicle,'static').text='true'
        for plugin in vehicle.findall('plugin'):
            vehicle.remove(plugin)
        for link in vehicle.findall('link'):
            for sensor in link.findall('sensor'):
                if sensor.get('name')!='ms200':
                    link.remove(sensor)
        world.append(vehicle)
    return ET.tostring(root,encoding='unicode')


def capture(out):
    import rclpy
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node=rclpy.create_node('laser_calibration_recorder')
    counts=dict.fromkeys(CARS,0)
    with (out/'raw.csv').open('x') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(['robot','first_ns','angle_min','angle_increment',*[f'r{i}' for i in range(450)]])
        def record(car,scan):
            if counts[car]>=30:
                return
            if scan.header.frame_id!='lidar_frame' or len(scan.ranges)!=450:
                raise ValueError('Unexpected MS200 frame')
            t=scan.header.stamp
            w.writerow([car,t.sec*10**9+t.nanosec,scan.angle_min,scan.angle_increment,*scan.ranges])
            counts[car]+=1
        for car in CARS:
            node.create_subscription(LaserScan,'/'+car+'/scan',lambda m,c=car:record(c,m),20)
        deadline=time.monotonic()+45
        while min(counts.values())<30:
            if time.monotonic()>deadline:
                raise TimeoutError(counts)
            rclpy.spin_once(node,timeout_sec=.1)
    node.destroy_node()
    rclpy.shutdown()
    print(counts,flush=True)


if __name__=='__main__':
    out=Path(tempfile.mkdtemp(dir=Path(__file__).parent,prefix='static.'))
    print(out,flush=True)
    scene=out/'fixture.world'
    scene.write_text(fixture())
    with (out/'gazebo.log').open('w') as log:
        gz=subprocess.Popen(['gzserver','--seed',str(SEED),'-s','libgazebo_ros_init.so','--verbose',
                             str(scene)],stdout=log,stderr=log)
        try:
            capture(out)
        finally:
            gz.send_signal(signal.SIGINT)
            status=gz.wait(timeout=15)
            (out/'gazebo.exit').write_text(str(status)+'\n')
            if status:
                raise RuntimeError(f'Gazebo exit {status}')
