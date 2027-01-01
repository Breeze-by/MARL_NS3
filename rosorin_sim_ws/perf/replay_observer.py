"""Offline reproduction of the recorder's 37-reader graph at tbrx3112 shutdown.

Use bag CDRs, recorded empty per-car contacts and the AP's shared map CDRs.
There is no original publisher of the global /contacts. Preserve the observer's
registered subscription. Use real shutdown TF events after the last bag clock.
Gazebo, Nav2 and the simulation clock coordinator are never started.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
import os
from pathlib import Path
import signal
import sqlite3
import sys
import time

import rclpy
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tools.exp02.observe import ROBOTS, subscribe_to_case
from tools.tb_compact import codec
from tools.tb_t98 import secure_dds
from tools.tb_wifi import pcap

TASK = Path('/mnt/local-runs/tbrx3112')
CASE = TASK/'w2f1a2'
OUT = Path('/tmp/output')
NS = 10**9


def shared_frames():
    with (CASE/'wifi/txrx.csv').open() as data:
        refs = [r for r in csv.DictReader(data) if int(r['flow']) in (33,53,73)]
    payloads = defaultdict(bytearray)
    for p in pcap.packets(CASE/'wifi/tx0.pcap'):
        if p['kind']!='tcp' or not p['payload']:
            continue
        dest = p['dport']-22000
        buf = payloads[dest]
        at = p['tcp_seq']-1
        n = min(len(buf)-at,len(p['payload']))
        assert n>=0 and buf[at:at+n]==p['payload'][:n]
        buf.extend(p['payload'][n:])
    for r in refs:
        dst = int(r['dst'])
        i = int(r['tcp_seq'])-1
        body = codec.decode(bytes(payloads[dst][i:i+int(r['bytes'])]))[codec.HEADER.size:]
        yield int(r['rx_ns']), f'/tb{dst}/shared_navigation/map', body


def tf_frame(record):
    msg = TFMessage()
    for v in record['transforms']:
        t = TransformStamped()
        t.header.stamp.sec,t.header.stamp.nanosec = divmod(v['source_sim_ns'],NS)
        t.header.frame_id = v['frame_id']
        t.child_frame_id = v['child_frame_id']
        d, q = t.transform.translation, t.transform.rotation
        d.x,d.y,d.z = v['translation']
        q.x,q.y,q.z,q.w = v['rotation']
        msg.transforms.append(t)
    return serialize_message(msg)


def data(start):
    timeline = []
    snapshots = []
    tail = []
    with (TASK/'observe/w2f1a2.jsonl').open() as f:
        for line in f:
            d = json.loads(line)
            if d['kind']=='observer_stats':
                snapshots.append(d)
            if d['kind']=='contacts':
                assert not d['states']
                m = ContactsState()
                m.header.frame_id = d['frame_id']
                m.header.stamp.sec,m.header.stamp.nanosec = divmod(d['source_sim_ns'],NS)
                timeline.append((d['clock_sim_ns'],d['topic'],serialize_message(m)))
            if d['kind']=='clock':
                last_clock = d
            if d['kind']=='tf' and (d['clock_sim_ns'] or 0)>=59_460_000_000:
                tail.append((d['rx_mono_ns'],d['topic'],tf_frame(d)))
    assert d['kind']=='observer_end'
    graph = max((r['topics'] for r in snapshots),
                key=lambda table:sum(len(q['publishers']) for q in table.values()))
    assert not graph['/contacts']['publishers']
    with sqlite3.connect('file:'+str(CASE/'bag/bag_0.db3')+'?mode=ro',uri=True) as db:
        query = 'select timestamp,name,data from messages join topics on topics.id=topic_id order by timestamp,messages.id'
        for stamp,topic,body in db.execute(query):
            if topic in graph:
                timeline.append((stamp,topic,body))
    shared = list(shared_frames())
    # Before shared-map activation the relay publishes its own local map.
    for name in ROBOTS:
        topic = '/'+name+'/shared_navigation/map'
        first = min(t for t,k,_ in shared if k==topic)
        shared.extend((t,topic,b) for t,k,b in timeline if k=='/'+name+'/map' and t<first)
    timeline.extend(shared)
    prior = {}
    events = []
    for stamp,topic,body in sorted(timeline,key=lambda e:e[0]):
        if stamp<start:
            prior[topic] = body
        else:
            events.append((stamp-start,topic,body))
    # Seed the partial replay with the last real sample of each stream.
    events = [(0,k,b) for k,b in prior.items()]+events
    return graph, events, [(t-last_clock['rx_mono_ns'],k,b) for t,k,b in tail], d['rx_mono_ns']-last_clock['rx_mono_ns']


def wait_for(condition, process, timeout, message):
    until = time.monotonic()+timeout
    while not condition():
        if process.poll() is not None:
            raise SystemExit(process.returncode if process.returncode>0 else 128-process.returncode)
        if time.monotonic()>until:
            raise RuntimeError(message)
        time.sleep(.05)


def run(args,wrapper):
    import subprocess
    start = round(args.start*NS)
    graph,events,tail,after = data(start)
    secure_dds.create(secure_dds.ROOT)
    os.environ.update(secure_dds.security_env(secure_dds.ROOT,92))
    output = OUT/'observer.jsonl'
    env = dict(os.environ)
    env['LD_LIBRARY_PATH'] = env['LD_LIBRARY_PATH'].removeprefix('/tmp/publisher:')
    if env['ASAN']=='1':
        env.update(LD_PRELOAD='libasan.so.6:libstdc++.so.6',PYTHONMALLOC='malloc')
    cmd=[*wrapper,sys.executable,'-B','/mnt/tools/exp02/observe.py','--output',str(output)]
    groups = defaultdict(list)
    writers = defaultdict(dict)
    sent = Counter()
    contexts = {}
    def close(group):
        for node in groups.pop(group):
            node.destroy_node()
        contexts.pop(group).shutdown()

    class Fixture:
        def subscribe(self, kind, topic, robot, msg_type, encode, qos):
            for p in graph[topic]['publishers']:
                key = p['namespace'],p['node']
                group = 'gazebo' if key[1] in ('gazebo','baseline_contacts','gz01_observer_state') else key
                if group not in contexts:
                    ctx = Context()
                    ctx.init(args=[],domain_id=92)
                    contexts[group]=ctx
                if key not in nodes:
                    node=rclpy.create_node(key[1],namespace=key[0],context=contexts[group],
                                           enable_rosout=False,start_parameter_services=False)
                    nodes[key]=node
                    groups[group].append(node)
                offered = p['qos']
                policy=QoSProfile(depth=qos.depth, reliability=ReliabilityPolicy[offered['reliability']],
                                  durability=DurabilityPolicy[offered['durability']])
                writers[topic][key[1]]=nodes[key].create_publisher(msg_type,topic,policy)

    def play(batch, rate):
        anchor = time.monotonic_ns()
        for delay,topic,body in batch:
            due = (delay/rate+anchor-time.monotonic_ns())/NS
            if due>0:
                time.sleep(due)
            pubs = writers[topic]
            if topic.endswith('/tf'):
                key = 'ekf_filter_node' if body[20:25]==b'odom\0' else 'robot_ports'
            else:
                key = 'robot_ports' if 'robot_ports' in pubs else next(iter(pubs))
            pubs[key].publish(body)
            sent[topic]+=1

    nodes = {}
    with (OUT/'observer.log').open('xb') as log, subprocess.Popen(cmd,env=env,stdout=log,stderr=log) as process:
        try:
            wait_for(lambda:output.exists() and output.stat().st_size,process,180,'recorder not ready')
            with output.open() as source:
                ready = json.loads(source.readline())
            assert ready['kind']=='observer_ready' and ready['pid']==process.pid and ready['topics'].keys()==graph.keys()
            subscribe_to_case(Fixture(),ROBOTS)
            assert set(writers)==set(graph)-{'/contacts'}
            wait_for(lambda:all(pub.get_subscription_count() for w in writers.values() for pub in w.values()),
                     process,150,'DDS matching incomplete')
            # Publisher-side discovery can finish before the subscriber has
            # matched. Wait for the recorder's own (unmodified) graph snapshot.
            desired = {k:len(v['publishers']) for k,v in graph.items()}
            def matched():
                with output.open() as source:
                    for line in source:
                        if line.endswith('\n') and line.startswith('{"kind":"observer_stats"'):
                            snapshot=json.loads(line)['topics']
                            if {k:len(v['publishers']) for k,v in snapshot.items()}==desired:
                                return True
                return False
            wait_for(matched,process,150,'Recorder-side DDS matching incomplete')
            print('participants',len(contexts),'publishers',sum(len(w) for w in writers.values()),
                  'events',len(events),'shutdown_tf',len(tail),flush=True)
            play(events,args.speed)
            # The recorded final /clock is followed by a wall-clock shutdown
            # interval. The gateway disappears first, the supervisor last.
            close(('/','net01_gateway_r'))
            stopped = time.monotonic_ns()
            play(tail,1)
            for group in list(contexts):
                if group!=('/','base01_observer'):
                    close(group)
            time.sleep(max(0,(after+stopped-time.monotonic_ns())/NS-.2))
            close(('/','base01_observer'))
            time.sleep(.2)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            process.wait(timeout=120)
            (OUT/'exit.json').write_text(json.dumps(dict(returncode=process.returncode,
                start=args.start,speed=args.speed,sent=sent),indent=2))
            print('observer returncode',process.returncode,flush=True)
            if process.returncode!=0:
                raise SystemExit(process.returncode if process.returncode>0 else 128-process.returncode)
    with output.open() as f:
        for line in f:
            last=line
    end=json.loads(last)
    assert end['kind']=='observer_end' and end['signal']=='SIGINT' and not end['error']
    assert end['topics'].keys()==graph.keys()
    missing = [k for k in writers if not end['topics'][k]['received']]
    stages = [json.loads(l)['stage'] for l in (OUT/'observer.log').read_text().splitlines() if l.startswith('{"role": "independent_observer",')]
    summary = dict(stages=stages,sent=sent,received={k:s['received'] for k,s in end['topics'].items()},missing=missing)
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2))
    assert not missing,missing
    differences = {k:(sent[k],v) for k,v in summary['received'].items() if sent[k]!=v}
    assert not differences, differences
    assert stages == ['library_verified','stopping','executor_closed','node_destroyed','references_released'], stages
    print('received',len(writers),'active topics;',len(graph),'subscriptions;',stages,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start',type=float,default=45.)
    parser.add_argument('--speed',type=float,default=1.)
    i=sys.argv.index('--')
    args=parser.parse_args(sys.argv[1:i])
    if not (0<=args.start<59.4 and args.speed>0):
        parser.error('Expected starting simulation time in [0,59.4) and positive rate')
    run(args,sys.argv[i+1:])
