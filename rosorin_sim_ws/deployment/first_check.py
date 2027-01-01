#!/usr/bin/env python3
"""ROSORIN 首次盘点。只读元数据，不打开串口、不启动驱动、不发布控制消息。"""
import argparse
import os
import platform
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

INTEREST = re.compile(r'motor|encod|tick|wheel|speed|rps|rpm|odom|imu|cmd_vel|scan|joint|'
                      r'guard|stop|lidar|velocity|chassis|/tf(_static)?$|/clock$|/map$|battery',re.I)


def environment():
    print('=== ROSORIN 只读检查，不代表允许行驶 ===')
    print('平台', platform.machine(), 'Python', platform.python_version())
    for file in ('/proc/device-tree/model','/etc/nv_tegra_release','/etc/os-release'):
        p=Path(file)
        if p.is_file():
            lines=p.read_text(errors='replace').strip('\0').splitlines()
            print(file, next((s for s in lines if s.startswith('PRETTY_NAME=')),lines[0]))
    for key in ('ROS_DISTRO','ROS_VERSION','ROS_DOMAIN_ID','RMW_IMPLEMENTATION',
                'ROS_LOCALHOST_ONLY','MACHINE_TYPE','LIDAR_TYPE','need_compile'):
        print(key,os.environ.get(key,'未显式设置'))
    for path in ('/dev/rrc','/dev/lidar','/dev/ldlidar'):
        p=Path(path)
        print(path, str(p.resolve()) if p.exists() else '不存在或链接失效')
    print('串口候选（未打开）', sorted(p.name for pat in ('ttyACM*','ttyUSB*')
                                for p in Path('/dev').glob(pat)))
    if shutil.which('systemctl') and Path('/run/systemd/system').exists():
        result=subprocess.run(['systemctl','is-active','start_app_node.service'],
                              capture_output=True,text=True,timeout=5)
        print('start_app_node.service',result.stdout.strip() or '状态未知，需在宿主机检查')
    else:
        print('当前环境不能判断宿主机服务状态')


def sample(node,topics,rclpy):
    from sensor_msgs.msg import LaserScan,Imu,JointState
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    kinds={'sensor_msgs/msg/LaserScan':LaserScan,'sensor_msgs/msg/Imu':Imu,
           'sensor_msgs/msg/JointState':JointState,'nav_msgs/msg/Odometry':Odometry}
    records={}
    def collect(msg,name):
        stamp=msg.header.stamp
        times,stamps,_=records[name]
        times.append(time.monotonic())
        stamps.append(stamp.sec*10**9+stamp.nanosec)
        records[name][2]=msg
    for name,types in topics:
        if len(types)==1 and types[0] in kinds:
            records[name]=[[],[],None]
            node.create_subscription(kinds[types[0]],name,
                lambda msg,n=name:collect(msg,n),qos_profile_sensor_data)
    print('=== 约 5 秒静态订阅，最佳努力模式。接收频率仅作初筛 ===')
    if not records:
        print('未发现可采样的四种标准消息类型')
        return
    end=time.monotonic()+5
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
    for name,(times,stamps,msg) in records.items():
        if msg is None:
            print(name,'无样本，请核对发送状态、域、QoS')
            continue
        hz=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0
        backward=sum(b<=a for a,b in zip(stamps,stamps[1:]))
        print(name,'帧数',len(times),'约 %.1f Hz'%hz,'frame',msg.header.frame_id,
              '零时间戳',stamps.count(0),'非递增',backward)
        if isinstance(msg,LaserScan):
            print('  点数',len(msg.ranges),'角步长 rad',msg.angle_increment,
                  '逐点间隔 s',msg.time_increment,'圈周期 s',msg.scan_time)
        elif isinstance(msg,JointState):
            print('  关节名',list(msg.name),'速度字段长度',len(msg.velocity))
        elif isinstance(msg,Odometry):
            print('  child_frame',msg.child_frame_id)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sample',action='store_true',help='额外订阅现有标准传感器和里程计话题约 5 秒')
    opt=parser.parse_args()
    environment()
    try:
        import rclpy
        from ament_index_python.packages import get_package_prefix,PackageNotFoundError
    except ImportError as err:
        print('当前 Python 未能加载 ROS 2。请在机器人原有 ROS 2 终端或对应容器内运行。',err)
        return 2
    print('=== 当前 ROS 环境中的包路径 ===')
    for pkg in ('controller','ros_robot_controller','ros_robot_controller_msgs',
                'peripherals','sclidar_ros2','oradar_lidar','robot_localization',
                'slam_toolbox','nav2_controller','multi_robot','rosorin_description'):
        try:
            print(pkg,get_package_prefix(pkg))
        except PackageNotFoundError:
            print(pkg,'当前环境未找到')
    rclpy.init(args=[])
    node=rclpy.create_node('rosorin_inventory_'+str(os.getpid()),enable_rosout=False,
                            start_parameter_services=False)
    try:
        time.sleep(4)
        print('=== 当前域节点和命名空间 ===')
        for name,ns in sorted(node.get_node_names_and_namespaces()):
            print(ns.rstrip('/')+'/'+name)
        topics=sorted(node.get_topic_names_and_types())
        print('=== 全部话题及类型，重点话题列出发布者 P 与订阅者 S ===')
        for name,types in topics:
            print(name,','.join(types))
            if INTEREST.search(name+' '+','.join(types)):
                for tag,peers in [('P',node.get_publishers_info_by_topic(name)),
                                  ('S',node.get_subscriptions_info_by_topic(name))]:
                    print(' ',tag,[p.node_namespace.rstrip('/')+'/'+p.node_name for p in peers])
        print('=== 相关服务（不调用） ===')
        for name,types in sorted(node.get_service_names_and_types()):
            if INTEREST.search(name+' '+','.join(types)):
                print(name,','.join(types))
        if opt.sample:
            sample(node,topics,rclpy)
        print('=== 结束。发现话题不证明数据来自编码器，未发现也不证明硬件不支持 ===')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__=='__main__':
    sys.exit(main())
