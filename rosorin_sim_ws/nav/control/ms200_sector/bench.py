"""Static Gazebo comparison, one original MS200 and one sector version per pose.

ROS_DOMAIN_ID=85 GAZEBO_MASTER_URI=http://127.0.0.1:11485 ./ros.sh xvfb-run -a python3 -m nav.control.ms200_sector.bench
"""
from copy import deepcopy
import json
import math
from pathlib import Path
import signal
import statistics
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

import rclpy
from sensor_msgs.msg import LaserScan
from drive.model import model, BASE
from nav.control.ms200_sector import apply
from nav.room import box

CHANNELS = ('original', 'sector', 'seeded')
CARS = ('tb1','tb2','tb3')


def scene():
    world = ET.fromstring('<sdf version="1.6"><world name="lidar"><physics name="ode" type="ode">'
        '<max_step_size>.001</max_step_size><real_time_update_rate>500</real_time_update_rate>'
        '</physics></world></sdf>')
    space = world.find('world')
    for args in [('east','2 0 .5','.1 4 1'),('west','-4 0 .5','.1 4 1'),('north','0 3 .5','3 .1 1')]:
        space.append(ET.fromstring(box(*args)))
    for car, pose in zip(CARS, ['0 0 0 0 0 0', '0.31 0.5 0 0 0 1.25', '-.5 .1 0 0 0 -2.2']):
        platform = ET.SubElement(space,'model',name=car)
        ET.SubElement(platform,'pose').text = pose
        ET.SubElement(platform,'static').text = 'true'
        link = ET.SubElement(platform,'link',name='base_link')
        ET.SubElement(link,'pose').text = ' '.join(map(str,BASE))+' 0 0 0'
        source = ET.fromstring(model(car)).find(".//sensor[@name='ms200']")
        for channel in CHANNELS:
            sensor = deepcopy(source)
            sensor.set('name',channel)
            if channel != 'original':
                apply(sensor, 731 if channel=='seeded' else None)
            plugin = sensor.find('plugin')
            plugin.set('name',channel)
            for topic in ('scan','scan_raw'):
                ET.SubElement(plugin.find('ros'),'remapping').text = topic+':='+channel+'_'+topic
            link.append(sensor)
    return ET.tostring(world,encoding='unicode')


def test(folder):
    rclpy.init()
    node = rclpy.create_node('sector_lidar_check')
    scans = {}
    def receive(key, msg):
        stamp = msg.header.stamp
        scans[key][stamp.sec*10**9+stamp.nanosec] = msg

    for car in CARS:
        for channel in CHANNELS:
            key = car,channel
            scans[key] = {}
            node.create_subscription(LaserScan, f'/{car}/{channel}_scan',
                                     lambda msg,k=key:receive(k,msg),10)
    deadline = time.monotonic()+25
    while len(common := sorted(set.intersection(*(set(s) for s in scans.values())))) < 20:
        if time.monotonic() > deadline:
            raise TimeoutError({key:len(rows) for key,rows in scans.items()})
        rclpy.spin_once(node, timeout_sec=.1)
    report = dict(first=common[0], last=common[-1], n=len(common), cars={})
    passed = all(t2-t1==100000000 for t1,t2 in zip(common,common[1:]))
    for car in CARS:
        metadata = True
        different, changed, shifted, delta = 0,0,0,[]
        for stamp in common:
            old, new, seeded = [scans[car,k][stamp] for k in CHANNELS]
            metadata &= (len(old.ranges)==len(new.ranges)==len(seeded.ranges)==450 and all(
                getattr(old,k)==getattr(new,k) for k in (
                    'header','angle_min','angle_max','angle_increment','scan_time','time_increment','range_min','range_max')))
            for a,b,c in zip(old.ranges,new.ranges,seeded.ranges):
                different += a!=b
                changed += math.isfinite(a)!=math.isfinite(b)
                shifted += b!=c
                if math.isfinite(a) and math.isfinite(b):
                    delta.append(abs(a-b))
        report['cars'][car] = dict(metadata=metadata, changed_validity=changed, different_ranges=different,
                                  finite=len(delta), max_delta_m=max(delta), seeded_different=shifted)
        passed &= metadata and changed==0 and max(delta)<.0011 and shifted>0
    readings = [statistics.median(scans['tb1','sector'][t].ranges[i] for t in common) for i in (0,112,225,337)]
    report['tb1_F_L_B_R_m'] = [v if math.isfinite(v) else None for v in readings]
    passed &= all(abs(v-x)<.03 for v,x in zip(readings,[1.944,2.95,3.956])) and math.isinf(readings[-1])
    report['passed'] = passed
    print(report,flush=True)
    (folder/'results.json').write_text(json.dumps(report,indent=2)+'\n')
    node.destroy_node()
    rclpy.shutdown()
    if not passed:
        raise SystemExit(1)


if __name__=='__main__':
    folder = Path(tempfile.mkdtemp(prefix='bench.',dir=Path(__file__).parent))
    print(folder,flush=True)
    scene_path = folder/'scene.world'
    scene_path.write_text(scene())
    with (folder/'gazebo.log').open('w') as log:
        server = subprocess.Popen(['gzserver','--verbose','--seed','731','-s','libgazebo_ros_init.so',
                                  str(scene_path)],stdout=log,stderr=log)
        try:
            test(folder)
        finally:
            server.send_signal(signal.SIGINT)
            server.wait(timeout=15)
