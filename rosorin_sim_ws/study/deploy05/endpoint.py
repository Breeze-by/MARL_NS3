"""One independent ROS process per endpoint. The connected socket is the local
interface to the simulator radio, never a channel to another endpoint."""
from collections import deque
import json
import os
from pathlib import Path
import signal
import socket
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Int64

from nav.campaign import Capture
from nav.fleet import Car, Dispatch, ManageLifecycleNodes, NS
from study.deploy05.mission import configure


def main(folder,i,fd):
    configure()
    config=json.loads((folder/'order.json').read_text())
    net=socket.socket(fileno=fd)
    net.settimeout(.5)
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node(f'deployment_endpoint_{i}')
    now=lambda:node.get_clock().now().nanoseconds
    closing=False
    events=[]
    inbox=deque()
    actual=[]
    if i:
        car=Car(node,i,'explore',events,True)
        car.gate.hold=None
        release=node.create_publisher(Int64,f'/tb{i}/guard/resume',1)
        held=None
    else:
        starts={int(j):tuple(p) for j,p in config['starts'].items()}
        hq=Dispatch('explore',starts,events,True)
        capture=Capture(folder)

    def stop(*_):
        nonlocal closing
        closing=True

    def request(kind,*fields):
        net.sendall(json.dumps([kind,*fields],separators=(',',':'),allow_nan=False).encode())

        if kind=='end':
            # The hub must consume the end request before this socket is closed.
            # Discard late handoffs without recording them as applied decisions.
            net.settimeout(3.)
            while True:
                data=net.recv(524288)
                if not data or data==b'stop':
                    break

    def down(dst,up,cmd):
        request('tx',t,dst,cmd)

    def pump():
        while True:
            try:
                data=net.recv(524288,socket.MSG_DONTWAIT)
            except BlockingIOError:
                break
            if not data or data==b'stop':
                stop()
                return
            inbox.append(json.loads(data))

    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    net.settimeout(None)
    last=beat=grid=authorize=0
    ready=False
    stable=None
    discovery_due=0
    last_discovery=None
    if i and config.get('repair'):
        lifecycle={f'/tb{i}/{name}/change_state' for name in
                   ('controller_server','planner_server','smoother_server','behavior_server',
                    'bt_navigator','waypoint_follower','velocity_smoother')}
    last_fault=None
    start=time.monotonic()
    t=0
    active=False
    incident=0
    recovery_step=0
    injected=False
    try:
        while not closing:
            rclpy.spin_once(node,timeout_sec=.01)
            t=now()
            pump()
            if closing:
                break
            while inbox and inbox[0][1]<=t:
                key,rx,src,sent,msg=inbox.popleft()
                actual.append([key,t])
                if i:
                    if msg['type']=='resume':
                        accepted=(msg['seq']==car.seq and msg['epoch']==car.gate.hold
                                  and not car.gate.fault and 0<=t-sent<150_000_000)
                        if accepted:
                            release.publish(Int64(data=msg['epoch']))
                        events.append([t,i,'release_received',msg['seq'],msg['epoch'],accepted])
                    elif car.gate.hold is not None and msg['type'] in ('goal','rotate'):
                        events.append([t,i,'refused',msg['seq'],'comm_hold'])
                    else:
                        car.receive(sent,msg,t)
                else:
                    hq.receive(src,msg)
                    if msg['type']=='map':
                        capture.put(t,src,msg)
            if t==last:
                continue
            last=t
            if i:
                if car.started is None and config.get('repair') and t>=discovery_due:
                    discovery_due=t+100_000_000
                    missing=sorted(lifecycle.difference(dict(node.get_service_names_and_types())))
                    if config.get('shared_turn'):
                        # Preserve the real bringup gate. Record only transitions,
                        # so a missing first grid is distinguishable from Nav2 discovery.
                        discovery=dict(missing_services=missing,grid=bool(car.grid),
                                       odom=bool(car.odom),map_tf=bool(car.correction),
                                       manager=car.startup.service_is_ready())
                        if discovery!=last_discovery:
                            print(json.dumps(dict(clock_ns=t,**discovery)),flush=True)
                            last_discovery=discovery
                    if not missing:
                        if stable is None:
                            stable=time.monotonic()
                    else:
                        stable=None
                discovery_ok=(not config.get('repair') or
                              (stable is not None and time.monotonic()-stable>=2.))
                if (car.started is None and car.grid and car.odom and car.correction and discovery_ok
                        and time.monotonic()-start>=3 and car.startup.service_is_ready()):
                    events.append([t,i,'startup_request',time.monotonic()-start])
                    car.started=car.startup.call_async(ManageLifecycleNodes.Request(
                        command=ManageLifecycleNodes.Request.STARTUP))
                if not ready and car.started and car.started.done():
                    if not car.started.result().success:
                        request('end',t,'startup_failed')
                        break
                    if car.active:
                        ready=True
                        request('booted',t)
                if held!=car.gate.hold:
                    held=car.gate.hold
                    events.append([t,i,'hold' if held else 'released',car.seq,held])
                if car.contacts:
                    request('end',t,'contact')
                    break
                if car.gate.fault and last_fault is None:
                    last_fault=t
                    events.append([t,i,'local_trip',car.gate.fault])
                if t>=beat and car.odom and car.correction:
                    locked=bool(car.drive and car.drive[14] and max(map(abs,car.drive[5:13]))<.01)
                    request('tx',t,0,dict(car.state(),hold=held,locked=locked))
                    beat=t+100_000_000
                if t>=grid and car.grid:
                    request('tx',t,0,dict(type='map',**car.grid))
                    grid=t+500_000_000
            else:
                if t>=beat:
                    for dst in (1,2,3):
                        # Drop two outbound heartbeats only in the explicit
                        # non-RF pause test. The guard still uses true source time.
                        if config['fault']=='pause' and dst==2 and 35*NS<=t<35*NS+200_000_000:
                            events.append([t,dst,'paused_tx'])
                            continue
                        down(dst,False,dict(type='heartbeat'))
                    beat=t+100_000_000
                if config['fault']=='repeat' and hq.started and t>hq.started+15*NS and not injected:
                    first=next((e for e in events if e[2]=='sent'),None)
                    if first:
                        _,j,_,seq,x,y=first
                        a,b=starts[j]
                        down(j,False,dict(type='goal',seq=seq,xy=[x-a,y-b]))
                        events.append([t,j,'repeat_goal',seq])
                        injected=True
                trips=[s['fault'] for s in hq.states.values() if s['fault']]
                paused={k:s for k,s in hq.states.items() if s.get('hold')}
                if trips:
                    if not incident:
                        incident=t
                        events.append([t,0,'incident',trips])
                    reason=None
                    if config['fault']=='restart' and t-incident<5*NS:
                        # Continue observing the replacement while stopping all
                        # other active tasks. A tripped car is never rearmed.
                        reason=None
                        if t>=recovery_step:
                            for j,s in hq.states.items():
                                if s['status']=='active' and not s['waiting']:
                                    down(j,False,dict(type='traffic',command='wait',seq=s['seq']))
                            recovery_step=t+100_000_000
                    elif len(trips)>1 or trips[0]!='heartbeat' or t-incident>=6*NS:
                        reason='fault_'+trips[0]
                    elif t>=recovery_step:
                        recovery_step=t+100_000_000
                        # Only continue pre-existing Nav2 actions with a fresh,
                        # immobile peer and no live route conflict. Never re-arm it.
                        from nav.traffic import Traffic
                        safe=len(hq.states)==len(hq.grids)==3 and all(
                            0<=t-s['stamp']<400_000_000 and s['ready']
                            and 0<=t-hq.grids[k]['stamp']<2*NS and (not s['fault'] or s['locked'])
                            for k,s in hq.states.items())
                        frozen={j:(dict(s,status='immobile',fault=None,path=[]) if s['fault'] else s)
                                for j,s in hq.states.items()}
                        conflicts=Traffic(starts).update(t,frozen) if safe else {}
                        for j,s in hq.states.items():
                            if not s['fault'] and s['status']=='active':
                                wait=not safe or not s['path'] or conflicts.get(j)=='wait'
                                if (not wait and s['hold'] and hq.pending.get(j)==s['seq']
                                        and min(s['stamp'],hq.grids[j]['stamp'])>s['hold']):
                                    down(j,False,dict(type='resume',seq=s['seq'],epoch=s['hold']))
                                    events.append([t,j,'authorize',s['seq'],s['hold'],hq.grids[j]['stamp']])
                                if s['waiting']!=wait:
                                    action='wait' if wait else 'go'
                                    down(j,False,dict(type='traffic',command=action,seq=s['seq']))
                                    events.append([t,j,'degraded',s['seq'],action])
                elif paused:
                    reason=None
                    if t>=authorize and len(hq.grids)==len(hq.states)==3 and all(
                            s['ready'] and 0<=t-s['stamp']<400_000_000 and
                            0<=t-hq.grids[k]['stamp']<2*NS for k,s in hq.states.items()):
                        for k,s in paused.items():
                            if (min(s['stamp'],hq.grids[k]['stamp'])>s['hold'] and
                                    hq.pending.get(k,s['seq'])==s['seq']):
                                down(k,False,dict(type='resume',seq=s['seq'],epoch=s['hold']))
                                events.append([t,k,'authorize',s['seq'],s['hold'],hq.grids[k]['stamp']])
                        authorize=t+100_000_000
                    # A paused car cannot take a goal. Retire an already
                    # completed no-op decision on time, without advancing
                    # the idle evidence or ignoring an expired decision.
                    job=hq.explorer.job
                    if job is not None and job.done() and not job.result()[2]:
                        reason=hq.explorer.step(t,hq.states,hq.grids,hq.pending,
                                                None,events,drain=True)
                    hq.explorer.recent.clear()
                else:
                    reason=hq.decide(t,down)
                if hq.started and not active:
                    request('running',hq.started)
                    active=True
                if reason or (hq.started and t-hq.started>=config['budget']*NS):
                    request('end',t,reason or 'budget')
                    break
    finally:
        report=dict(domain=int(os.environ['ROS_DOMAIN_ID']),pid=os.getpid(),events=events,
                    seen=actual,clock=t)
        if i:
            car.stop.publish(Bool(data=True))
            if car.status=='active':
                car.action.cancel_goal_async()
            deadline=time.monotonic()+6
            while time.monotonic()<deadline and not (
                    car.drive and car.drive[14] and max(map(abs,car.drive[5:13]))<.01
                    and car.status not in ('active','pending')):
                rclpy.spin_once(node,timeout_sec=.04)
                if car.status=='active' and not car.canceling:
                    car.canceling=True
                    car.action.cancel_goal_async()
            report['car']=dict(fault=car.gate.fault,when=car.gate.when,seq=car.seq,
                status=car.status,contacts=car.contacts,frames=car.contact_frames,drive=car.drive)
        else:
            capture.close()
            hq.explorer.worker.shutdown()
            report['start']=hq.started
            (folder/'received.json').write_text(json.dumps(dict(states=hq.states,grids=hq.grids,starts=starts)))
        (folder/f'app{i}.json').write_text(json.dumps(report))
        node.destroy_node()
        rclpy.shutdown()
        net.close()


if __name__=='__main__':
    main(Path(sys.argv[1]),int(sys.argv[2]),int(sys.argv[3]))
