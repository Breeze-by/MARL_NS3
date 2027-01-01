"""Simulator-side network device and lifetime supervisor. No task allocator here."""
from collections import deque
import json
import math
import os
from pathlib import Path
import socket
import sys
import time

from gazebo_msgs.msg import ModelStates
import rclpy

from drive.check import read_pose
from nav.deploy_wifi import Link

NS=10**9
ROOT=Path(__file__).parent


def run(out,starts,start_car,spawn,args):
    base=int(os.environ['ROS_DOMAIN_ID'])
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('gazebo_ns3')
    now=lambda:node.get_clock().now().nanoseconds
    wall=time.monotonic()
    burst=args.fault if args.fault in ('brief','blackout','isolate','compact') else None
    link=Link(out,'explore',[(x,y,0) for x,y in starts.values()],os.getpid(),True,args.wifi_seed,
              burst=burst,journal='handoff.jsonl',prompt=True,buffered=args.repair)
    fence=None
    if args.joint and args.sync:
        from study.deploy06.sync import Fence
        fence=Fence(out)
    track=[]
    def witness(msg):
        poses=[]
        for i in (1,2,3):
            k=msg.name.index(f'tb{i}')
            v=msg.twist[k].linear
            poses.append([*read_pose(msg.pose[k]),math.hypot(v.x,v.y)])
        link.wifi.positions=[(p[0],p[1],.15) for p in poses]
        link.wifi.model_updates+=1
        track.append([now(),poses])
    node.create_subscription(ModelStates,'/model_states',witness,1)
    corrections={}
    restart={}
    endpoints={}
    sockets={}
    ingress=deque()
    def boot(i):
        spawn(f'hardware{i}',[str(ROOT/'build/hardware'),str(i),str(base)])
        parent,client=socket.socketpair(type=socket.SOCK_SEQPACKET)
        fd=client.fileno()
        endpoints[i]=spawn(f'endpoint{i}',[sys.executable,'-B','-m','study.deploy05.endpoint',
                    str(out),str(i),str(fd)],domain=base+1+i,pass_fds=(fd,))
        client.close()
        sockets[i]=parent
        if i:
            corrections[i]=start_car(i)
    reason=None
    end=start=last=0
    injected=False
    try:
        boot(0)
        boot(1)
        while not reason:
            rclpy.spin_once(node,timeout_sec=.05)
            t=now()
            if fence:
                fence.check()
            if time.monotonic()-wall>args.budget*3+90 or (not start and time.monotonic()-wall>85):
                reason='wall_timeout'
                break
            if t==last:
                continue
            last=t
            if args.fault=='restart' and start and 2 in corrections:
                old=corrections[2]
                if not restart and t>=start+12*NS:
                    # Only the test's own scan correction process is stopped.
                    old.terminate()
                    restart.update(stopped=t,old_pid=old.pid)
                elif restart and 'new_pid' not in restart and old.poll() is not None and t>=restart['stopped']+NS:
                    new=spawn('replacement2',old.args,domain=base+3)
                    restart.update(restarted=t,new_pid=new.pid,old_code=old.returncode)
                    (out/'restart.json').write_text(json.dumps(restart,indent=2))
            for i,s in list(sockets.items()):
                while not reason:
                    try:
                        buf=s.recv(524288,socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if not buf:
                        reason='endpoint_exit'
                        break
                    kind,stamp,*fields=json.loads(buf)
                    if kind=='tx':
                        dst,payload=fields
                        if (i==0)==(dst==0):
                            raise ValueError('Unexpected radio direction')
                        ingress.append((i,dst,stamp,payload))
                    elif kind=='booted' and i<3:
                        boot(i+1)
                    elif kind=='running':
                        start=stamp
                    elif kind=='end':
                        end=stamp
                        reason=fields[0]
            if reason:
                break
            if args.joint and args.stall_ms and not injected and start and t>=start+8*NS:
                # Test host descheduling only. No alteration to packets,
                # heartbeat timestamps, ns-3 delays or watchdog parameters.
                before=time.monotonic_ns()
                time.sleep(args.stall_ms/1000.)
                after=time.monotonic_ns()
                (out/'test-stall.json').write_text(json.dumps(dict(t=t,wall_ns=after-before)))
                injected=True
            responses=fence.step(link,t) if fence else link.step(t)
            for src,dst,sent,msg in responses:
                if dst in sockets:
                    data=json.dumps([link.rx_id,t,src,sent,msg],separators=(',',':')).encode()
                    sockets[dst].sendall(data)
            while ingress and ingress[0][2]<=t:
                src,dst,stamp,msg=ingress.popleft()
                link.send(src or dst,bool(src),msg,source=stamp)
            if fence:
                fence.commit(link,t)
    finally:
        if fence:
            fence.close()
        end=end or now()
        for i,s in sockets.items():
            if endpoints[i].poll() is None:
                try:
                    s.send(b'stop')
                except (BrokenPipeError,ConnectionResetError):
                    pass
        link.close()
        for i,child in endpoints.items():
            child.wait(timeout=12)
            sockets[i].close()
        apps={i:json.loads((out/f'app{i}.json').read_text()) for i in endpoints
              if (out/f'app{i}.json').exists()}
        applied={key:(i,t) for i,r in apps.items() for key,t in r['seen']}
        # Preserve the raw radio handoff ledger and the per-process receipts.
        # Frames drained at teardown are never credited to application decisions.
        records=[]
        missing=[]
        with (out/'handoff.jsonl').open() as f:
            for line in f:
                row=json.loads(line)
                key,sent,rx,at,src,dst,kind,seq=row
                if key in applied:
                    target,stamp=applied.pop(key)
                    if target!=dst or stamp<at:
                        raise ValueError('Receipt does not match radio handoff')
                    row[3]=stamp
                elif not kind.startswith('drain_'):
                    row[6]='unapplied_'+kind
                    if start and start<=at<end:
                        missing.append(key)
                records.append(row)
        if applied:
            raise ValueError('Unmatched application receipt')
        records.sort(key=lambda x:x[3])
        with (out/'deliveries.jsonl').open('x') as f:
            for row in records:
                print(json.dumps(row),file=f)
        log=sorted((e for r in apps.values() for e in r['events']),key=lambda e:e[0])
        report=dict(mode='explore',fixed_wmm=True,reason=reason,start=start,end=end,wall_s=time.monotonic()-wall,
                    events=log,cars={i:r['car'] for i,r in apps.items() if i},unapplied=missing,
                    domains={i:r['domain'] for i,r in apps.items()},simulator=base)
        (out/'trial.json').write_text(json.dumps(report,indent=2))
        (out/'track.json').write_text(json.dumps(track))
        print('trial',reason,'missing',len(missing),flush=True)
        node.destroy_node()
        rclpy.shutdown()
