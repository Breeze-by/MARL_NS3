"""Single-car loop-closure endurance trial. Only offline observers consume model states."""
import csv,json,math,os,re,signal,subprocess,sys,time
from pathlib import Path
from contextlib import ExitStack
from xml.etree import ElementTree as ET
sys.path.insert(0,'/media')
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data,DurabilityPolicy,QoSProfile
from rcl_interfaces.srv import GetParameters
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from std_msgs.msg import Header,Float64MultiArray,Bool,String
from gazebo_msgs.msg import ModelStates,ContactsState
from nav_msgs.msg import Odometry,OccupancyGrid
from tf2_msgs.msg import TFMessage
from nav.qualify import route,scene,costmap_floor_cell
from drive.check import read_pose
from drive.response import set_solver

here=Path(__file__).parent
duration=70
seed=1391281982
out=here/sys.argv[1]
out.mkdir()
# Keep the real scan, clock and pose validation untouched. Limit mutex contention
# during full occupancy-map reconstruction and disable the unused manual GUI.
source=Path('/media/nav/single.launch.py').read_text()
source=source.replace("sys.path.insert(0, str(Path(__file__).parent))","sys.path.insert(0, '/media/nav')")
source=source.replace("Path(__file__).parent/'control'", "Path('/media/nav/control')")
if source.count("map_update_interval=0.5)")!=1:
    raise ValueError('Unexpected SLAM launch configuration')
source=source.replace("map_update_interval=0.5)",
    "map_update_interval=1.0,enable_interactive_mode=False,scan_queue_size=3)")
launch=out/'single.launch.py'
source=source.replace('from fusion import localization', "from fusion import localization\nsys.path.insert(0,'/media/study/deploy05/endurance')\nfrom bias_eval import no_bias")
source=source.replace('*fusion,', '*fusion,*no_bias(),')
launch.write_text(source)
raw_imu=Path('/media/nav/raw_imu.py').read_text()
if 'SignalHandlerOptions.NO' not in raw_imu:
    raise ValueError('Expected updated IMU shutdown handler')
(out/'raw_imu.py').write_text(raw_imu)
world=ET.fromstring(scene('loop-on',1.))
set_solver(world,'sor0.9')
from nav.control.ms200_sector import apply
apply(world.find(".//sensor[@name='ms200']"),seed)
arena=world.find('world')
arena.find('physics/real_time_update_rate').text='0'
pace=ET.SubElement(arena,'plugin',name='rosorin_pace',filename='/media/nav/pace/build/librosorin_sector_pace.so')
for key,value in [('step_hz','1000'),('trace',str(out/'pace.csv')),('steps',str(out/'physics-steps.csv'))]:
    ET.SubElement(pace,key).text=value
plugin=world.find(".//plugin[@name='rosorin_drive']")
plugin.set('filename','/media/drive/parking-build/build/librosorin_drive.so')
plugin.find('command_topic').text='guarded_cmd_vel'
ET.ElementTree(world).write(out/'scene.world')
targets=route('loop-on')

def run(stream,events):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    n=rclpy.create_node('endurance',namespace='/tb1')
    client=ActionClient(n,NavigateToPose,'navigate_to_pose')
    params=n.create_client(GetParameters,'controller_server/get_parameters')
    beat=n.create_publisher(Header,'guard/heartbeat',1)
    stop=n.create_publisher(Bool,'motion_stop',1)
    now=lambda:n.get_clock().now().nanoseconds
    n.create_timer(.1,lambda:beat.publish(Header(stamp=n.get_clock().now().to_msg())))
    data={}; contacts=[]; state={'goal':0,'maps':0,'frames':0}
    def observe(msg):
        i=msg.name.index('tb1')
        v=msg.twist[i]
        data['actual']=read_pose(msg.pose[i])
        data['speed']=math.hypot(v.linear.x,v.linear.y)
    from sensor_msgs.msg import LaserScan
    def stamp(msg):
        return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    for topic in ('scan','scan_corrected'):
        n.create_subscription(LaserScan,topic,lambda m,k=topic:data.update({k:stamp(m)}),qos_profile_sensor_data)
    def tf(m):
        for tr in m.transforms:
            if tr.header.frame_id=='map' and tr.child_frame_id=='odom':
                p,q=tr.transform.translation,tr.transform.rotation
                data['tf']=(p.x,p.y,2*math.atan2(q.z,q.w))
                data['tf_ns']=stamp(tr)
    def contact(m):
        state['frames']+=1
        if m.states:
            stop.publish(Bool(data=True))
            contacts.append([now(),m.states[0].collision1_name,m.states[0].collision2_name])
    def grid(m):
        state['maps']+=1
        data['grid']=m
    def odom(m,k):
        data[k]=read_pose(m.pose.pose)
        data[k+'_ns']=m.header.stamp.sec*10**9+m.header.stamp.nanosec
    n.create_subscription(ModelStates,'/model_states',observe,qos_profile_sensor_data)
    n.create_subscription(ContactsState,'contacts',contact,qos_profile_sensor_data)
    n.create_subscription(OccupancyGrid,'map',grid,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for topic,key in [('odom_raw','raw'),('odom','ekf'),('odom_off','off')]:
        n.create_subscription(Odometry,topic,lambda m,k=key:odom(m,k),10)
    from sensor_msgs.msg import Imu
    def log_imu(m,key):
        q=m.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)) if key!='imu_corrected' else None
        imu_log.writerow([stamp(m),key,m.angular_velocity.z,yaw])
    for key in ('imu','imu_off','imu_corrected'):
        n.create_subscription(Imu,key,lambda m,k=key:log_imu(m,k),qos_profile_sensor_data)
    n.create_subscription(TFMessage,'tf',tf,50)
    n.create_subscription(String,'guard/status',lambda m:data.update(guard=json.loads(m.data)),1)
    n.create_subscription(Float64MultiArray,'drive_diagnostics',lambda m:data.update(drive=list(m.data)),10)
    def wait(done,seconds=30):
        deadline=time.monotonic()+seconds
        while not done():
            if time.monotonic()>deadline:raise TimeoutError((now(),list(data)))
            rclpy.spin_once(n,timeout_sec=.1)
    # As in fleet startup, let the local DDS graph and sensor TF settle before
    # lifecycle activation. An immediate cold start lost a service reply.
    startup=n.create_client(ManageLifecycleNodes,'lifecycle_manager_navigation/manage_nodes')
    wait(lambda:all(k in data for k in ('actual','tf','grid','drive','raw','ekf','off','guard')) and
        all(k in data['guard'][4] for k in ('heartbeat','scan','map_tf','odom')) and
        state['frames'] and startup.service_is_ready() and now()>=3_000_000_000,45)
    ready=startup.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
    wait(ready.done)
    if not ready.result().success:
        raise RuntimeError('Lifecycle startup rejected')
    wait(lambda:client.server_is_ready() and params.service_is_ready() and
        'Managed nodes are active' in (out/'nav.log').read_text(),30)
    handle=params.call_async(GetParameters.Request(names=['goal_checker.xy_goal_tolerance','FollowPath.xy_goal_tolerance']))
    wait(handle.done)
    tol=[v.double_value for v in handle.result().values]
    if tol!=[.1,.1]:raise RuntimeError(tol)
    slam_pid=re.search(r'multirobot_slam_toolbox_node-\d+\]: process started with pid \[(\d+)\]',(out/'nav.log').read_text())[1]
    rss=Path('/proc')/slam_pid/'status'
    start=now(); begin=time.monotonic(); end=start+duration*10**9
    writer=csv.writer(stream)
    writer.writerow(['sim_ns','elapsed_s','host_s','goal','x','y','yaw','speed','raw_x','raw_y','raw_yaw',
                     'ekf_x','ekf_y','ekf_yaw','slam_x','slam_y','slam_yaw','raw_ns','ekf_ns',
                     'map_ns','map_count','width','height','slam_rss_kib','blocked','contacts','tf_ns','scan_ns','corrected_ns','off_x','off_y','off_yaw','off_ns'])
    sample_due=start; memory_due=start; memory=0
    def sample():
        nonlocal memory_due,memory,sample_due
        t=now()
        if t>=memory_due:
            memory=int(re.search(r'VmRSS:\s+(\d+)',rss.read_text())[1])
            memory_due=t+5*10**9
        a,b,yaw=data['tf']; x,y,z=data['ekf']
        fused=(a+x*math.cos(yaw)-y*math.sin(yaw),b+x*math.sin(yaw)+y*math.cos(yaw),z+yaw)
        m=data['grid']; stamp=m.header.stamp
        writer.writerow([t,(t-start)/1e9,time.monotonic()-begin,state['goal'],*data['actual'],data['speed'],
             *data['raw'],*data['ekf'],*fused,data['raw_ns'],data['ekf_ns'],stamp.sec*10**9+stamp.nanosec,
             state['maps'],m.info.width,m.info.height,memory,data['guard'][3],len(contacts),data['tf_ns'],data.get('scan'),data.get('scan_corrected'),*data['off'],data['off_ns']])
        sample_due=t+50_000_000
    def emit(event,**kw):
        print(json.dumps(dict(t=now(),elapsed_s=(now()-start)/1e9,goal=state['goal'],event=event,**kw)),
              file=events,flush=True)
    def fault():
        return bool(contacts or data['guard'][0])
    def pause(until):
        while now()<until and not fault():
            if now()>=sample_due:sample()
            stamp=now()
            wait(lambda:now()>stamp,8)
    emit('start',duration=duration,tolerances=tol,targets=targets,seed=seed,slam_pid=slam_pid)
    sample()
    reason='duration'
    try:
        while now()<end and not fault():
            idx=state['goal']%len(targets);state['goal']+=1
            x,y,yaw=targets[idx]
            cell=costmap_floor_cell(data['grid'],x,y)
            if cell is None or cell>0:
                emit('unavailable',target=targets[idx],cell=cell)
                pause(min(end,now()+2*10**9))
                continue
            goal=NavigateToPose.Goal()
            goal.pose.header.frame_id='map';goal.pose.header.stamp=n.get_clock().now().to_msg()
            p=goal.pose.pose;p.position.x=x;p.position.y=y
            p.orientation.z=math.sin(yaw/2);p.orientation.w=math.cos(yaw/2)
            emit('sent',target=targets[idx],cell=cell)
            sent=client.send_goal_async(goal); wait(sent.done)
            h=sent.result()
            if not h.accepted:
                emit('rejected');pause(min(end,now()+10**9));continue
            result=h.get_result_async(); limit=min(end,now()+55*10**9)
            while not result.done() and not fault() and now()<limit:
                if now()>=sample_due:sample()
                mark=now()
                wait(lambda:now()>mark or result.done() or fault(),8)
            if not result.done():
                if now()>=end or fault():stop.publish(Bool(data=True))
                h.cancel_goal_async();wait(result.done)
            emit('terminal',status=result.result().status)
            pause(now()+600_000_000)
            sample()
            emit('settle_sample',drive=data['drive'],target=targets[idx])
        if fault():reason='guard_or_contact'
    finally:
        stop.publish(Bool(data=True))
        wait(lambda:data['drive'][14]==1 and max(map(abs,data['drive'][5:13]))<.01,10)
        sample()
        emit('end',reason=reason,contacts=contacts,guard=data['guard'],drive=data['drive'],host_s=time.monotonic()-begin)
        n.destroy_node();rclpy.shutdown()

with ExitStack() as stack:
    imu_log=csv.writer(stack.enter_context((out/'imu.csv').open('x')))
    imu_log.writerow(['sim_ns','topic','wz','yaw'])
    procs=[]
    def spawn(key,args):
        log=stack.enter_context((out/(key+'.log')).open('x'))
        procs.append((key,subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)))
    try:
        spawn('gazebo',['gzserver','--seed',str(seed),'-s','libgazebo_ros_init.so','--verbose',str(out/'scene.world'),
                        '--ros-args','--params-file','/media/nav/clock.yaml','--'])
        spawn('guard',[sys.executable,'-B','-m','nav.guard','/tb1'])
        spawn('deskew',[sys.executable,'-B','-m','nav.deskew','--ros-args','-r','__ns:=/tb1','-p','use_sim_time:=true'])
        spawn('nav',['ros2','launch',str(launch),'use_ekf:=true','loop_closing:=true',
                     'arrival:=approach','coordinated:=true','autostart:=False'])
        with (out/'trace.csv').open('x',buffering=1) as stream,(out/'events.jsonl').open('x') as journal:
            run(stream,journal)
    finally:
        codes={}
        for name,p in reversed(procs):
            p.send_signal(signal.SIGINT)
            codes[name]=p.wait(timeout=30)
        (out/'exit.json').write_text(json.dumps(codes))
