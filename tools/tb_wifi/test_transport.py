"""Isolated, real secured ROS and Wi-Fi transport. No robot or Gazebo."""
from collections import deque
import csv
from functools import partial
import json
from pathlib import Path
import time
import unittest
from unittest.mock import patch

from tools.tb_comm import limits
from tools.tb_t98 import gateway, gateway_audit, test_gateway
from . import audit, radio, transport


STARTS = [(-3,-4,0),(-4,4,0),(5,-3,0)]
MS = 1_000_000


class TransportTest(unittest.TestCase):
    def test_independent_release(self):
        rows = [dict(sequence=i,tcp_channel=channel,flow=34,due_monotonic_ns=0)
                for i,channel in enumerate((1,2,1,0,3),1)]
        pending = deque((r['tcp_channel'],r) for r in rows)
        arrivals = {i:i for i in (2,3,4,5)}
        self.assertEqual(transport.release_channels(pending,arrivals,1,'open_ingress'),[2,4,5])
        self.assertEqual(arrivals,{3:3})
        arrivals[1] = 1
        self.assertEqual(transport.release_channels(pending,arrivals,2,'closing_drain'),[1,3])
        self.assertFalse(pending or arrivals)
        events = [dict(meta=dict(native_id=i,tcp_channel=rows[i-1]['tcp_channel'],
                                 endpoint_receive_monotonic_ns=t),monotonic_ns=t)
                  for t,i in enumerate((2,4,5,1,3),1)]
        audit.check_dispatch(rows,events)
        with self.assertRaises(ValueError):
            audit.check_dispatch(rows,events+[events[-1]])
        with self.assertRaises(ValueError):
            audit.check_dispatch(rows,[*events[:3],events[-1],events[-2]])

    def test_interval_boundaries(self):
        self.assertEqual(radio.project(0,10,100,140,100),0)
        self.assertEqual(radio.project(0,10,100,140,140),9)
        for args in ((0,10,100,100,100),(10,0,100,140,120),(0,10,100,140,141)):
            with self.subTest(args=args),self.assertRaises(ValueError):
                radio.project(*args)

    def test_clocked_dispatch(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_wifi.test_transport import TransportTest; TransportTest().clocked_dispatch()')

    def clocked_dispatch(self):
        """Drive the real worker with known monotonic times, including a skipped tick."""
        from nav_msgs.msg import Path as Plan
        from rclpy.serialization import serialize_message

        link = radio.Radio(7,'/tmp',radio.online_profile('good',58738542,7),STARTS)
        body = serialize_message(Plan())
        zero = time.monotonic_ns()-200*MS
        rows = []

        def submit(robot,sim,host):
            i = len(rows)+1
            stamp = zero+host*MS
            meta = dict(sender=robot,receiver=0,flow=20*robot+14,native_id=i,
                        endpoint_capture_monotonic_ns=stamp,source_stamp_ns=sim*MS)
            row = dict(sequence=i,capture_sim_ns=sim*MS,capture_monotonic_ns=stamp)
            link.submit(link.encode((meta,body,0)),row)
            rows.append(row)

        def advance(sim,drain=False):
            deadline = time.monotonic()+3
            link.pump(sim*MS,drain)
            while link.waiting:
                self.assertLess(time.monotonic(),deadline)
                link.pump(sim*MS,drain)

        try:
            link.anchor(0,zero)
            link.anchor(10*MS,zero+40*MS)
            submit(1,10,50)
            submit(2,10,50)
            submit(3,10,70)
            advance(10)
            self.assertEqual(len(link.queue),3)
            self.assertFalse(link.arrivals or link.in_flight)
            link.anchor(20*MS,zero+80*MS)
            submit(1,20,90)
            advance(20)
            self.assertEqual(len(link.queue),1)
            self.assertNotIn('wifi_admit_ns',rows[-1])
            link.anchor(40*MS,zero+120*MS)
            advance(40)
            submit(3,40,130)
            advance(40,True)
            self.assertEqual([r['capture_sim_ns']//MS for r in rows],[10,10,10,20,40])
            self.assertEqual([r['wifi_admit_kind'] for r in rows],['interval']*4+['drain'])
            for i in range(1,6):
                self.assertEqual(link.arrivals.pop(i)[1],body)
        finally:
            link.close()
        self.assertTrue(link.clean)
        expected = [12_500_000,12_500_000,17_500_000,25_000_000,40_000_000]
        self.assertEqual([r['wifi_admit_ns'] for r in rows],expected)
        with (link.directory/'txrx.csv').open() as stream:
            native = {int(r['id']):int(r['capture_ns']) for r in csv.DictReader(stream)}
        self.assertEqual(native,dict(enumerate(expected,1)))

    def test_wifi(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_wifi.test_transport import TransportTest; TransportTest().exercise()')

    def exercise(self):
        config = radio.online_profile('good',58738542,7)
        limits.install_gateway()
        limits.install_audit()
        audit.install('good',config['seed'])
        link = partial(radio.Radio,directory='/tmp',config=config,starts=STARTS)
        fixture = test_gateway.GatewayTests()
        fixture.exchange = self.exchange
        with patch.multiple(gateway,Loopback=link,d0_gateway=transport.factory(config)):
            fixture.exercise()
        native = json.loads(Path('/tmp/wifi/summary.json').read_bytes())
        self.assertTrue(native['clean'])
        stats = audit.timing(Path('/tmp/wifi'),self.frames,30_000_000_000,native)
        self.assertEqual(stats['supervision'],2)
        self.assertGreaterEqual(stats['business'],6)  # May also admit periodic Action readiness.
        self.reject_bad_timing(native)

    def reject_bad_timing(self,native):
        directory = Path('/tmp/wifi')
        frame = next(r for r in self.frames if r['flow']==34)
        for key in ('wifi_admit_ns','capture_sim_ns','capture_monotonic_ns'):
            with self.subTest(field=key),self.assertRaises(ValueError):
                changed = frame.copy()
                if key=='capture_monotonic_ns':
                    del changed[key]
                else:
                    changed[key] += 1
                rows = [changed if r is frame else r for r in self.frames]
                audit.timing(directory,rows,30_000_000_000,native)
        bad = Path('/tmp/altered')
        bad.mkdir()
        for name in ('anchors.csv','mobility.csv'):
            (bad/name).symlink_to(directory/name)
        with (directory/'txrx.csv').open() as stream:
            records = list(csv.DictReader(stream))
        for key in ('capture_ns','write_ns'):
            with self.subTest(native_field=key):
                with (bad/'txrx.csv').open('w') as stream:
                    writer = csv.DictWriter(stream,fieldnames=records[0].keys())
                    writer.writeheader()
                    changed = dict(records[0])
                    changed[key] = int(changed['capture_ns'])-1
                    writer.writerows([changed,*records[1:]])
                with self.assertRaises(ValueError):
                    audit.timing(bad,self.frames,30_000_000_000,native)

    def exchange(self,g,rx):
        from gazebo_msgs.msg import ModelStates
        from geometry_msgs.msg import Pose
        from nav_msgs.msg import OccupancyGrid, Path as Plan
        from rclpy.node import Node
        from rclpy.serialization import serialize_message
        from rclpy.time import Time
        from std_msgs.msg import String
        from topic_wire import qos

        c = Node('central_fixture',context=g.c.context)
        r = Node('robot_fixture',context=g.r.context)
        g.executors[0].add_node(c)
        g.executors[1].add_node(r)
        states = ModelStates(name=['tb1','tb2','tb3'],pose=[Pose(),Pose(),Pose()])
        for i,p in enumerate(states.pose):
            p.position.x = float(i+2)
        # No clock/model hub in this fixture.
        with patch.object(g.hub,'network_position'):
            g.models(states)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 200
        grid.info.resolution = .05
        grid.info.origin.orientation.w = 1.
        grid.info.map_load_time.sec = 1
        grid.data = [42]*40000
        flows = {34:Plan(),54:Plan(),74:Plan(),33:grid,53:grid,73:grid,89:grid,
                 95:String(data='{"kind":"fixed_startup_initialized"}')}
        received = {k:[] for k in flows}
        pubs = {}
        for k in flows:
            spec = g.wires['C'].specs[k]
            src,dst = (r,c) if spec['direction']=='up' else (c,r)
            pubs[k] = src.create_publisher(spec['cls'],spec['topic'],qos(spec))
            dst.create_subscription(spec['cls'],spec['topic'],received[k].append,qos(spec))
        def wait_for(done,step=0):
            deadline = time.monotonic()+5
            while not done():
                if time.monotonic()>=deadline:
                    radio = g.delay_queue.tcp
                    self.fail(str((g.r.get_clock().now().nanoseconds,radio.target,radio.waiting,
                        len(radio.in_flight),len(radio.queue),len(g.delay_queue.pending),
                        {k:len(v) for k,v in received.items()},[r['flow'] for r in g.delay_queue.rows],
                        (Path('/tmp/wifi/worker.log').read_text())[:300])))
                self.assertIsNone(g.failure)
                for executor in g.executors:
                    executor.spin_once(timeout_sec=.001)
                if step and not g.delay_queue.tcp.waiting:
                    g.r.get_clock().set_ros_time_override(Time(nanoseconds=step))
                    step += radio_tick
                g._progress_transport()
        radio_tick = radio.TICK
        wait_for(lambda: all(pub.get_subscription_count() for pub in pubs.values()))
        g.r.get_clock().set_ros_time_override(Time(seconds=25))
        link = g.delay_queue.tcp
        wait_for(lambda: link.target==25_000_000_000 and not link.waiting)
        for k,msg in flows.items():
            pubs[k].publish(msg)
        wait_for(lambda: set(flows)<={row['flow'] for row in g.delay_queue.rows})
        self.assertFalse(any(received.values()))
        self.assertTrue(all('wifi_submit_monotonic_ns' not in r for r in g.delay_queue.rows
                            if r['flow'] in flows))
        wait_for(lambda: all(received.values()) and not g.delay_queue.pending,25_010_000_000)
        admitted = [r for r in g.delay_queue.rows if r['flow'] in flows]
        self.assertEqual({r['capture_sim_ns'] for r in admitted},{25_000_000_000})
        self.assertGreater(len({r['wifi_admit_ns'] for r in admitted}),1)
        for flow,msg in flows.items():
            self.assertEqual(len(received[flow]),1,flow)
            self.assertTrue(serialize_message(received[flow][0])==serialize_message(msg),flow)
        self.frames = g.delay_queue.rows
        log = dict(records=g.records,mode=g.mode,failure=g.failure,hub_deliveries=g.hub.deliveries)
        queue = dict(schema='ros-local-wall-delay-fifo-v1',delay_ns=0,frames=self.frames,
                     close=dict(admitted_frames_pending=len(g.delay_queue.pending)+len(g.direct)))
        gateway_audit.check_tcp(log)
        gateway_audit.check_fifo(log,queue,7)
