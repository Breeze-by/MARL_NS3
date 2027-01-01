"""ROSORIN deployment tests. Local sensor/actuator paths stay on the car.
All business messages cross ns-3 TCP. The test supervisor can only end the run.
World coordinates from Gazebo are used only for radio mobility and scoring.
"""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from gazebo_msgs.msg import ContactsState, ModelStates
from lifecycle_msgs.msg import TransitionEvent
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile
from std_msgs.msg import Header, Bool, Float64MultiArray, String
from tf2_msgs.msg import TFMessage

from drive.check import read_pose
from drive.model import model
from nav.guard import attach
from nav.room import room, box
from nav.deploy_wifi import Link

CARS = (1,2,3)
NS = 10**9
START = {1:(-1.55,0.),2:(1.6,-1.25),3:(-1.5,-1.35)}
# One lane, two directions. Pull clear into a bay before releasing to the next car.
ROUTE = [(1,1.35,0.),(1,1.35,1.25),(2,1.3,0.),(2,-1.3,0.),
         (2,-1.3,1.25),(3,-1.3,0.),(3,1.3,0.)]


def arena(mode, starts, rate, solver):
    root = ET.fromstring(room('tb1',True))
    world = root.find('world')
    world.find('physics/real_time_update_rate').text = str(round(1000*rate))
    if solver:
        from drive.response import set_solver
        set_solver(root,solver)
    for name in ('tb1','pillar'):
        world.remove(world.find(f"model[@name='{name}']"))
    if mode=='passage':
        for j,k in enumerate((-1,1)):
            world.append(ET.fromstring(box('partition'+str(j),f'0 {k*1.25} .4','.25 1.8 .8')))
    if mode=='explore':
        world.append(ET.fromstring(box('baffle','0.25 0 .4','.16 1.85 .8')))
    for i,(x,y) in starts.items():
        robot = model(f'tb{i}',pose=f'{x} {y} 0 0 0 0',use_ekf=True)
        world.append(ET.fromstring(robot.replace('>cmd_vel<','>guarded_cmd_vel<')))
    ET.SubElement(ET.SubElement(world,'plugin',name='state',
                  filename='libgazebo_ros_state.so'),'update_rate').text='50'
    return ET.tostring(root,encoding='unicode')


class Car:
    def __init__(self,node,idx,mode,events,integrated=False):
        ns = f'/tb{idx}/'
        self.node,self.idx,self.mode,self.events = node,idx,mode,events
        if integrated:
            self.gate=SimpleNamespace(fault=None,when=None,waiting=False,blocked=False,last=[])
            self.yielding=node.create_publisher(Bool,ns+'guard/yield',1)
            node.create_subscription(String,ns+'guard/status',self.guard_state,1)
        else:
            self.gate=attach(node,ns,exclusive_passage=mode=='passage')
        self.path=[]
        self.report_plan=os.getenv('ROSORIN_PLAN_TIME')=='1'
        self.canceling=False
        if integrated:
            node.create_subscription(NavPath,ns+'plan',self.plan,qos_profile_sensor_data)
        self.beat = node.create_publisher(Header,ns+'guard/heartbeat',1)
        self.stop = node.create_publisher(Bool,ns+'motion_stop',1)
        self.client = ActionClient(node,NavigateToPose,ns+'navigate_to_pose')
        self.spin = ActionClient(node,Spin,ns+'spin')
        self.active=False
        self.startup=node.create_client(ManageLifecycleNodes,ns+'lifecycle_manager_navigation/manage_nodes')
        self.started=None
        node.create_subscription(TransitionEvent,ns+'bt_navigator/transition_event',
                                 self.transition,10)
        self.odom = self.correction = self.grid = self.drive = self.action = None
        self.status,self.seq,self.contact_frames = 'idle',0,0
        self.contacts = []
        node.create_subscription(TFMessage,ns+'tf',self.tf,50)
        node.create_subscription(ContactsState,ns+'contacts',self.contact,qos_profile_sensor_data)
        node.create_subscription(Float64MultiArray,ns+'drive_diagnostics',self.diag,10)
        node.create_subscription(OccupancyGrid,ns+'map',self.map,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def contact(self,msg):
        self.contact_frames+=1
        for s in msg.states:
            self.contacts.append([s.collision1_name,s.collision2_name])
            self.stop.publish(Bool(data=True))

    def plan(self,msg):
        if self.status in ('pending','active') and msg.header.frame_id=='map':
            self.plan_stamp=rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
            self.path=[[p.pose.position.x,p.pose.position.y] for p in msg.poses]

    def guard_state(self,msg):
        g=self.gate
        g.fault,g.when,g.waiting,g.blocked,g.last,*extra=json.loads(msg.data)
        if extra:
            g.hold=extra[0]

    def diag(self,msg):
        self.drive = list(msg.data)

    def tf(self,msg):
        for tr in msg.transforms:
            edges=(tr.header.frame_id,tr.child_frame_id)
            p,q = tr.transform.translation,tr.transform.rotation
            row = (p.x,p.y,2*math.atan2(q.z,q.w),rclpy.time.Time.from_msg(tr.header.stamp).nanoseconds)
            if edges==('map','odom'):
                self.correction = row
            elif edges==('odom','base_footprint'):
                self.odom = row

    def map(self,msg):
        m = msg.info
        p = m.origin.position
        self.grid = dict(stamp=rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds,
                         x=p.x,y=p.y,res=m.resolution,width=m.width,cells=list(msg.data))

    def transition(self,msg):
        self.active=msg.goal_state.label=='active'

    def state(self):
        x,y,yaw,stamp = self.odom
        a,b,t,_ = self.correction
        return dict(type='state',seq=self.seq,status=self.status,fault=self.gate.fault,
                    **({'plan_stamp':self.plan_stamp} if self.report_plan and self.path else {}),
                    path=self.path,waiting=self.gate.waiting,blocked=self.gate.blocked,
                    uuid=bytes(self.action.goal_id.uuid).hex() if self.action and
                    self.action.accepted and self.status!='pending' else None,
                    stamp=stamp,x=a+x*math.cos(t)-y*math.sin(t),y=b+x*math.sin(t)+y*math.cos(t),
                    yaw=yaw+t,active=self.active,inputs=list(self.gate.last),
                    ready=self.active and self.client.server_is_ready() and self.contact_frames>0
                    and all(k in self.gate.last for k in ('heartbeat','map_tf','scan','odom')))

    def receive(self,sent,msg,now):
        if msg['type']=='heartbeat':
            self.beat.publish(Header(stamp=rclpy.time.Time(nanoseconds=sent).to_msg()))
        elif msg['type']=='traffic':
            if self.seq!=msg['seq'] or self.status!='active' or self.canceling or now-sent>=NS:
                return
            command=msg['command']
            self.yielding.publish(Bool(data=command!='go'))
            if command=='cancel':
                self.canceling=True
                self.action.cancel_goal_async()
            self.events.append([now,self.idx,'traffic',self.seq,command])
        elif msg['type'] in ('goal','rotate'):
            if (self.gate.fault or self.status in ('pending','active') or
                    msg['seq']<=self.seq or now-sent>=NS):
                self.events.append([now,self.idx,'refused',msg['seq']])
                return
            if msg['type']=='rotate':
                client=self.spin
                goal=Spin.Goal()
                goal.target_yaw=.95
                goal.time_allowance.sec=8
            else:
                client=self.client
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id='map'
                goal.pose.header.stamp=self.node.get_clock().now().to_msg()
                goal.pose.pose.position.x,goal.pose.pose.position.y=msg['xy']
                yaw=msg.get('yaw',0.)
                goal.pose.pose.orientation.w=math.cos(yaw/2)
                goal.pose.pose.orientation.z=math.sin(yaw/2)
            self.seq = msg['seq']
            self.path=[]
            self.canceling=self.gate.waiting=False
            if hasattr(self,'yielding'):
                self.yielding.publish(Bool(data=False))
            self.status='pending'
            client.send_goal_async(goal).add_done_callback(self.accept)
            self.events.append([now,self.idx,'goal',msg])

    def accept(self,future):
        self.action = future.result()
        if not self.action.accepted:
            self.status='rejected'
            return
        self.status='active'
        def done(res):
            self.status={4:'succeeded',5:'canceled',6:'aborted'}[res.result().status]
            self.path=[]
            self.gate.waiting=False
            self.events.append([self.node.get_clock().now().nanoseconds,self.idx,self.status,self.seq])
        self.action.get_result_async().add_done_callback(done)


class Dispatch:
    """Central side has no access to Car or Gazebo. Use only decoded receipts."""
    def __init__(self,mode,starts,log,integrated=False):
        self.mode,self.starts,self.log=mode,starts,log
        self.states,self.grids,self.pending={},{},{}
        self.seq=self.cursor=0
        self.next=0
        self.scanning=False
        self.started=None
        self.traffic=None
        self.ready_since=None
        self.recovery=None
        self.reposition_watch=None
        self.clearance=None
        self.invalid_goal=None
        if integrated:
            from nav.traffic import Traffic
            self.traffic=Traffic(starts)
            if getattr(self.traffic,'recheck',False):
                from nav.goal_clearance import GoalClearance
                self.clearance=GoalClearance()
        if mode=='explore':
            from nav.fleet_frontier import Explorer
            self.explorer=Explorer(starts)
            self.explorer.traffic=self.traffic

    def receive(self,i,m):
        if m['type']=='state':
            self.states[i]=m
        elif m['type']=='map':
            self.grids[i]=m

    def decide(self,now,send):
        if now<max(self.next,5*NS) or len(self.states)<3 or len(self.grids)<3:
            return
        self.next=now+100_000_000
        commands={}
        if self.traffic and self.seq and not self.scanning:
            if hasattr(self.traffic,'observe'):
                self.traffic.observe(now,self.states,self.grids,self.pending,self.log)
            commands=self.traffic.update(now,self.states)
            for i,cmd in commands.items():
                if cmd!='cancel':
                    send(i,False,dict(type='traffic',command=cmd,seq=self.states[i]['seq']))
        if self.mode in ('burst','isolate') and self.seq:
            if now>=30*NS:
                return 'outage_complete'
            return
        for i,s in self.states.items():
            if s['fault']:
                return 'fault_'+s['fault']
            if not s['ready'] or not 0<=now-s['stamp']<400_000_000:
                self.ready_since=None
                if self.mode=='explore':
                    self.explorer.recent.clear()
                return
        def goal(i,x,y,*,yaw=None):
            self.seq+=1
            self.pending[i]=self.seq
            a,b=self.starts[i]
            if self.clearance:
                self.clearance.sent(i,self.seq,(x-a,y-b))
            command=dict(type='goal',seq=self.seq,xy=[float(x-a),float(y-b)])
            if yaw is not None:
                command['yaw']=float(yaw)
            send(i,False,command)
            self.log.append([now,i,'sent',self.seq,x,y])
        if self.mode in ('burst','isolate'):
            if now>=22*NS:
                for i in CARS:
                    goal(i,1.5,self.starts[i][1])
        elif self.mode=='passage':
            i,x,y=ROUTE[self.cursor]
            if i not in self.pending:
                goal(i,x,y)
                return
            s=self.states[i]
            if s['seq']!=self.pending[i] or s['status'] in ('pending','active'):
                return
            if s['status']!='succeeded':
                return 'action_'+s['status']
            a,b=self.starts[i]
            # A successful action alone must not free a passage.
            if abs(a+s['x'])<.55 or math.dist((a+s['x'],b+s['y']),(x,y))>.10:
                return 'not_clear'
            self.log.append([now,i,'clear',s['seq'],a+s['x'],b+s['y']])
            del self.pending[i]
            self.cursor+=1
            if self.cursor==len(ROUTE):
                return 'passage_complete'
        else:
            if not self.seq:
                if self.traffic:
                    if self.ready_since is None:
                        self.ready_since=now
                    if now-self.ready_since<NS:
                        return
                self.started=now
                self.scanning=True
                for i in CARS:
                    self.seq+=1
                    send(i,False,dict(type='rotate',seq=self.seq))
                return
            if self.scanning:
                if any(s['status'] in ('rejected','aborted','canceled') for s in self.states.values()):
                    return 'scan_failed'
                if not all(s['status']=='succeeded' for s in self.states.values()):
                    return
                self.scanning=False
            if self.traffic:
                def cancel(i):
                    send(i,False,dict(type='traffic',command='cancel',seq=self.pending[i]))
                if self.recovery:
                    i,seq,retreating=self.recovery
                    state=self.states[i]
                    if (self.reposition_watch and state['seq']==seq and state['status']=='active'):
                        old_t,old_pos,target=self.reposition_watch
                        pos=(state['x'],state['y'])
                        if state['waiting'] or math.dist(pos,old_pos)>=.04:
                            self.reposition_watch=(now,pos,target)
                        elif now-old_t>=12*NS and math.dist(pos,target)>.10:
                            self.log.append([now,i,'return_no_progress',seq,old_t,pos])
                            self.reposition_watch=None
                            self.traffic.canceling[i]=seq
                            commands[i]='cancel'
                    if state['seq']!=seq or state['status'] in ('active','pending'):
                        if state['seq']==seq and (commands.get(i)=='cancel' or self.invalid_goal==seq):
                            cancel(i)
                        return
                    self.recovery=None
                    self.reposition_watch=None
                    invalid=self.invalid_goal==seq
                    self.invalid_goal=None
                    if retreating:
                        self.pending.pop(i)
                        self.log.append([now,i,'retreat_result',seq,state['status']])
                    elif state['status']=='canceled':
                        self.explorer.on_cancel(i,seq,now)
                        self.pending.pop(i)
                        target=None if invalid else self.traffic.retreat(i,self.states,self.grids)
                        if target is not None:
                            self.log.append([now,i,'retreat',self.seq+1,*target])
                            goal(i,*target)
                            self.recovery=(i,self.seq,True)
                            return
                # A newly occupied destination needs reassignment, not a
                # physical retreat. Never preempt a traffic recovery.
                stale=None
                cause='occupied_goal'
                if 'cancel' not in commands.values():
                    if self.clearance:
                        stale=self.clearance.invalid(now,self.states,self.grids)
                    if stale is None and hasattr(self.explorer,'obsolete'):
                        stale=self.explorer.obsolete(now,self.states,self.grids,self.pending)
                        cause='obsolete_goal'
                    if stale is not None:
                        commands[stale]='cancel'
                for i,cmd in commands.items():
                    if cmd=='cancel' and self.pending.get(i)==self.states[i]['seq']:
                        reason=self.explorer.step(now,self.states,self.grids,self.pending,goal,self.log,drain=True)
                        if reason or self.explorer.job is not None:
                            return reason
                        if self.pending.get(i)==self.states[i]['seq']:
                            if i==stale:
                                self.invalid_goal=self.pending[i]
                                self.log.append([now,i,cause,self.invalid_goal,self.grids[i]['stamp']])
                            self.recovery=(i,self.pending[i],False)
                            cancel(i)
                            return
            if hasattr(self.explorer,'check_scans'):
                def rotate(i):
                    self.seq+=1
                    send(i,False,dict(type='rotate',seq=self.seq))
                    return self.seq
                def reposition(i,x,y):
                    self.log.append([now,i,'retreat',self.seq+1,x,y])
                    goal(i,x,y)
                    if getattr(self.explorer,'early_owner',None)==(i,None):
                        # Per-car reobservation must not block peers' cancellations.
                        return self.seq
                    self.recovery=(i,self.seq,True)
                    # A short observation move cannot monopolize recovery while
                    # Nav2 is repeatedly rejecting both spin and backup.
                    if hasattr(self.explorer,'recover_stall'):
                        s=self.states[i]
                        a,b=self.starts[i]
                        self.reposition_watch=(now,(s['x'],s['y']),(x-a,y-b))
                    return self.seq
                extra={'reposition':reposition} if hasattr(self.explorer,'relocating') else {}
                return self.explorer.step(now,self.states,self.grids,self.pending,goal,self.log,rotate=rotate,**extra)
            return self.explorer.step(now,self.states,self.grids,self.pending,goal,self.log)


def run(out,mode,starts,budget,start_car,wmm,args):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('fleet_trial')
    now=lambda:node.get_clock().now().nanoseconds
    events,track=[],[]
    cars={i:Car(node,i,mode,events,bool(args.map)) for i in CARS}
    hq=Dispatch(mode,starts,events,bool(args.map))
    link=Link(out,mode,[(x,y,0) for x,y in starts.values()],os.getpid(),wmm,args.wifi_seed)
    capture=None
    if args.map:
        from nav.campaign import Capture
        capture=Capture(out)
    def witness(msg):
        poses=[]
        for i in CARS:
            j=msg.name.index(f'tb{i}')
            v=msg.twist[j].linear
            poses.append([*read_pose(msg.pose[j]),math.hypot(v.x,v.y)])
        link.wifi.positions=[(p[0],p[1],.15) for p in poses]
        link.wifi.model_updates+=1
        track.append([now(),poses])
    node.create_subscription(ModelStates,'/model_states',witness,1)
    last=next_beat=next_map=0
    wall=time.monotonic()
    start=end=0
    reason='budget'
    launched=1
    start_car(launched)
    launch_wall=time.monotonic()
    try:
        while time.monotonic()-wall<budget*3+60:
            rclpy.spin_once(node,timeout_sec=.1)
            t=now()
            if t==last:
                continue
            last=t
            if any(c.contacts for c in cars.values()):
                reason='contact'
                break
            # Bring up one graph at a time, after all transition readers exist.
            # Concurrent Fast DDS service discovery lost lifecycle replies.
            current=cars[launched]
            if (current.started is None and current.grid and current.odom and current.correction
                    and current.startup.service_is_ready() and time.monotonic()-launch_wall>=3.):
                current.started=current.startup.call_async(ManageLifecycleNodes.Request(
                    command=ManageLifecycleNodes.Request.STARTUP))
            if current.started and current.started.done() and not current.started.result().success:
                reason='startup_failed'
                break
            if current.active and current.started and current.started.done() and launched<3:
                launched+=1
                start_car(launched)
                launch_wall=time.monotonic()
            if not hq.seq and time.monotonic()-launch_wall>30 and (
                    len(hq.states)<3 or not all(s['ready'] for s in hq.states.values())):
                events.append([t,0,'startup_failed',hq.states])
                reason='startup_failed'
                break
            for src,dst,sent,msg in link.step(t):
                if src:
                    hq.receive(src,msg)
                    if capture and msg['type']=='map':
                        capture.put(t,src,msg)
                else:
                    cars[dst].receive(sent,msg,t)
            if t>=next_beat:
                for i,c in cars.items():
                    link.send(i,False,dict(type='heartbeat'))
                    if c.odom and c.correction:
                        link.send(i,True,c.state())
                next_beat=t+100_000_000
            if t>=next_map:
                for i,c in cars.items():
                    if c.grid:
                        link.send(i,True,dict(type='map',**c.grid))
                next_map=t+500_000_000
            if len(hq.states)==len(hq.grids)==3:
                if not start:
                    start=t
                stop=hq.decide(t,link.send)
                if stop:
                    reason=stop
                    break
            if args.map and hq.started and t>=hq.started+budget*NS:
                break
            if not args.map and t>budget*NS:
                break
        else:
            reason='wall_timeout'
        end=now()
    finally:
        for c in cars.values():
            c.stop.publish(Bool(data=True))
            if c.status=='active':
                c.action.cancel_goal_async()
        if capture:
            capture.close()
        if mode=='explore':
            hq.explorer.worker.shutdown()
            (out/'received.json').write_text(json.dumps(dict(states=hq.states,grids=hq.grids,starts=starts)))
        limit=time.monotonic()+8
        while time.monotonic()<limit and not all(c.drive and c.drive[14] and
                max(map(abs,c.drive[5:13]))<.01 and c.status not in ('pending','active') for c in cars.values()):
            rclpy.spin_once(node,timeout_sec=.05)
        report=dict(mode=mode,fixed_wmm=wmm,reason=reason,start=hq.started or start,end=end,wall_s=time.monotonic()-wall,events=events,
                    cars={i:dict(fault=c.gate.fault,when=c.gate.when,seq=c.seq,status=c.status,
                                 contacts=c.contacts,frames=c.contact_frames,drive=c.drive)
                          for i,c in cars.items()})
        (out/'trial.json').write_text(json.dumps(report,indent=2))
        (out/'track.json').write_text(json.dumps(track))
        print(reason,report['cars'],flush=True)
        link.close()
        node.destroy_node()
        rclpy.shutdown()


def launch(args,*,runner=run):
    if args.out:
        out=Path(args.out)
        out.mkdir(parents=True)
    else:
        out=Path(tempfile.mkdtemp(prefix='fleet-'+args.mode+'.',dir='/media/nav'))
    print(out,flush=True)
    starts=START if args.mode=='passage' else {i:(-1.45,(i-2)*1.12) for i in CARS}
    scene=out/'scene.world'
    if args.map:
        from nav import campaign
        starts=campaign.setup(out,args)
    else:
        scene.write_text(arena(args.mode,starts,args.rate,args.solver))
    with ExitStack() as stack:
        children=[]
        def spawn(name,cmd,*,domain=None,pass_fds=()):
            if getattr(args,'sil',False) and name.startswith(('tb','gate','deskew')):
                domain=int(os.environ['ROS_DOMAIN_ID'])+1+int(name[-1])
            env=None if domain is None else dict(os.environ,ROS_DOMAIN_ID=str(domain))
            if getattr(args,'lidar_yaw',None) and name.startswith(('tb','deskew','gate','replacement')):
                env=dict(env or os.environ,ROSORIN_LIDAR_YAW=str(args.lidar_yaw['tb'+name[-1]]))
            stream=stack.enter_context((out/(name+'.log')).open('x'))
            child=subprocess.Popen(cmd,stdout=stream,stderr=subprocess.STDOUT,env=env,pass_fds=pass_fds)
            children.append((name,child))
            return child
        spawn('gazebo',['gzserver','--seed',str(args.seed),'-s','libgazebo_ros_init.so',
              '--verbose',str(scene),'--ros-args','--params-file','/media/nav/clock.yaml','--'])
        try:
            if args.map:
                spawn('observer',[sys.executable,'-B','-m','nav.vehicle_observer',str(out)])
            def start_car(i):
                correction=None
                if args.map:
                    spawn(f'gate{i}',[sys.executable,'-B','-m','nav.guard',f'/tb{i}'])
                    if os.getenv('ROSORIN_FLEET_STOP')=='1':
                        correction=spawn(f'deskew{i}',[sys.executable,'-B','-m','nav.deskew','--ros-args',
                            '-r',f'__ns:=/tb{i}','-p','use_sim_time:=true'])
                spawn(f'tb{i}',['ros2','launch','/media/nav/single.launch.py',
                      f'robot:=tb{i}','use_ekf:=true','autostart:=False',
                      'arrival:=approach' if args.map else 'arrival:=anchor',
                      'coordinated:=true' if args.map else 'coordinated:=false'])
                return correction
            if getattr(args,'sil',False):
                runner(out,starts,start_car,spawn,args)
            else:
                runner(out,args.mode,starts,args.budget,start_car,args.wmm,args)
        finally:
            codes={}
            for name,child in reversed(children):
                if name=='gazebo' and args.map and child.poll() is None and Path(f'/tmp/waffle-stop-{os.getpid()}.fifo').exists():
                    campaign.request_stop()
                else:
                    child.send_signal(signal.SIGINT)
                try:
                    codes[name]=child.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    child.kill()
                    codes[name]=child.wait()
            (out/'exit.json').write_text(json.dumps(codes))
    if any(codes.values()):
        raise RuntimeError(codes)
    if args.map:
        return
    from nav.fleet_score import score
    score(out)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['burst','isolate','passage','explore'])
    parser.add_argument('--map',choices=('x','z','w'))
    parser.add_argument('--seed',type=int,default=41084)
    parser.add_argument('--wifi-seed',type=int,default=22345)
    parser.add_argument('--out')
    parser.add_argument('--rate',type=float,default=.8)
    parser.add_argument('--budget',type=int,default=140)
    parser.add_argument('--solver',default='sor0.9')
    parser.add_argument('--wmm',action='store_true',help='Fixed per-connection WMM comparison for isolate')
    args=parser.parse_args()
    if args.map and (args.mode!='explore' or args.rate!=1 or os.getenv('ROSORIN_SIM_CONTROL')!='fresh'):
        parser.error('Integrated run requires explore, fresh and --rate 1')
    if args.wmm and args.mode!='isolate' and not args.map:
        parser.error('--wmm requires isolate or an integrated exploration map')
    launch(args)
