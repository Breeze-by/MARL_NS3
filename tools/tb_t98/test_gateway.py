"""Real isolated DDS and D0 FIFO, without Gazebo, ns-3, Nav2 or a robot."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

from . import gateway
from .cadence import HQ_REVISION
from .motion import REVISION
from .transport import TRANSPORT, WALL_TRANSPORT_PROFILE_ID


class GatewayTests(unittest.TestCase):
    def test_routes(self):
        self.assertEqual(len(gateway.ROUTES), 59)
        for flow, (src, dst) in gateway.ROUTES.items():
            rpc = (7 << 32) + 1 if flow >= 200 else 0
            gateway.check_route(src, dst, flow, rpc, 7)
            with self.assertRaises(ValueError):
                gateway.check_route(dst, src, flow, rpc, 7)
        for src, dst, flow, rpc in [(1, 2, 21, 0), (0, 2, 30, 0), (0, 2, 31, 0),
                                    (0, 3, 89, 0), (0, 2, 95, 0), (1, 0, 26, 0),
                                    (0, 1, 220, 1), (0, 1, 229, (7 << 32) + 1)]:
            with self.assertRaises(ValueError):
                gateway.check_route(src, dst, flow, rpc, 7)

    def test_isolated_dds(self):
        self.isolated('from tools.tb_t98.test_gateway import GatewayTests; GatewayTests().exercise()')

    @staticmethod
    def isolated(command):
        # Never put fixtures on the host's actual 91/92 graph or Fast DDS SHM.
        repo = Path(__file__).resolve().parents[2]
        base = repo.parents[1] / 'base-01-econ'
        subprocess.run([
            'bwrap', '--unshare-user', '--uid', '0', '--gid', '0', '--die-with-parent',
            '--unshare-net', '--unshare-ipc', '--unshare-pid', '--ro-bind', base/'isolation/rootfs', '/',
            '--tmpfs', '/tmp', '--tmpfs', '/root', '--dev', '/dev', '--proc', '/proc',
            '--ro-bind', '/sys', '/sys', '--ro-bind', base, '/project', '--ro-bind', repo, '/mnt',
            '--chdir', '/mnt', '/usr/bin/env', '-i', 'PATH=/usr/sbin:/usr/bin:/sbin:/bin',
            'HOME=/root', 'LANG=C.UTF-8', 'ROS_LOCALHOST_ONLY=1', 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
            'OPENBLAS_NUM_THREADS=1', '/bin/bash', '-c',
            'source /opt/ros/humble/setup.bash\nsource /project/workspace/install/setup.bash\n'
            'export PYTHONPATH=/mnt/net01:/mnt/net01e/followup01:$PYTHONPATH\n'
            'exec python3 -B -c "$1"', 'bash', command
        ], check=True, timeout=30)

    def exercise(self):
        import gateway as original
        from .secure_dds import ROOT, create
        create(ROOT)
        os.environ.update(NET01_DIRECT_REFERENCE='0', NET01_RAW_DESTINATION='1', NET01_MODE='A',
                          NET01_ROS_DELAY_WALL_MS='0', NET01_EXECUTION_PROFILE=WALL_TRANSPORT_PROFILE_ID,
                          NET01_CONTROLLER_EXIT_ADAPTER='net01e-graceful-v1')
        rx, tx = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        rx.settimeout(1)
        sys.argv = [gateway.__file__, str(tx.detach()), '--transport', TRANSPORT,
                    '--motion-revision', REVISION,
                    '--hq-revision', HQ_REVISION,
                    '--execution-profile', WALL_TRANSPORT_PROFILE_ID]

        def fixture(*, gateway_factory):
            # Only the clock/model Hub is absent. Install the original production
            # factory, contexts, executors, CDR adapters, guards and action wires.
            with socket.socket(socket.AF_UNIX) as listener:
                listener.bind('/tmp/hub')
                listener.listen(1)
                g = gateway_factory('A', '/tmp/hub', '/tmp', 7, execution_profile=WALL_TRANSPORT_PROFILE_ID,
                                    capture_central_map=True, adapter_qos_events='warning-free-v1')
                with listener.accept()[0]:
                    g.anchor, g.gz, g.hub.ready = dict(offset_ns=0), 0, True
                    g._progress_transport()
                    self.exchange(g, rx)
                    g.delay_queue.tcp.close()
                    for executor, context in zip(g.executors, g.contexts):
                        executor.shutdown()
                        for node in executor.get_nodes():
                            node.destroy_node()
                        context.shutdown()
                    g.hub.close()
            return 0

        with rx, patch.object(original, 'main', fixture):
            self.assertEqual(gateway.main(), 0)

    def exchange(self, g, rx):
        from nav_msgs.msg import OccupancyGrid, Path as Plan
        from rclpy.node import Node
        from std_msgs.msg import Bool, String
        from topic_wire import qos
        from .gateway_audit import check_fifo, check_tcp

        c = Node('central_fixture', context=g.c.context)
        r = Node('robot_fixture', context=g.r.context, namespace='/tb1')
        observer = Node('observer_fixture', context=g.r.context)
        inhibited = []
        observer.create_subscription(Bool,'/tb1/motion_stop',inhibited.append,1)
        g.executors[0].add_node(c)
        g.executors[1].add_node(r)
        g.executors[1].add_node(observer)

        def until(done):
            deadline = time.monotonic() + 4
            while not done():
                self.assertLess(time.monotonic(), deadline)
                for executor in g.executors:
                    executor.spin_once(timeout_sec=.001)
                g._progress_transport()

        self.assertEqual(g.delay_queue.delay_ns, 0)
        self.assertFalse({26, 46, 66} & g.wires['R'].specs.keys())
        for sender, receiver in [(2, 0), (1, 3)]:
            with self.assertRaises(ValueError):
                g.receive(dict(sender=sender, receiver=receiver, flow=34), b'', 0)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = grid.info.map_load_time.sec = 1
        grid.info.resolution = .125
        grid.info.origin.orientation.w = 1.
        grid.data = [42]
        flows = {34: Plan(), 33: grid, 89: grid, 95: String(data='{"kind":"fixed_startup_initialized"}')}
        seen = {f: [] for f in flows}
        pubs = {}
        for flow in flows:
            spec = g.wires['C'].specs[flow]
            source, sink = (r, c) if spec['direction'] == 'up' else (c, r)
            if flow in (89, 95):
                sink = observer
            pubs[flow] = source.create_publisher(spec['cls'], spec['topic'], qos(spec))
            sink.create_subscription(spec['cls'], spec['topic'], seen[flow].append, qos(spec))
        until(lambda: all(pub.get_subscription_count() for pub in pubs.values()))
        self.assertIsNone(gateway.graph_issue(g))
        # Suspend only the socket step, while FIFO admission and DDS continue.
        with patch.object(g.delay_queue.tcp, 'transfer', return_value=None):
            for f, msg in flows.items():
                pubs[f].publish(msg)
            until(lambda: len(g.delay_queue.pending) == len(flows))
            end = time.monotonic() + .1
            until(lambda: time.monotonic() >= end)
            self.assertFalse(any(seen.values()))
        header = gateway.HEADER
        self.assertEqual(rx.recv(4096), header.pack(0, 0) + g.central_map_captures[0][0])
        self.assertEqual(g.central_map_captures[0][1]['central_application_domain'], 91)
        until(lambda: all(seen.values()))
        for f, msg in flows.items():
            pubs[f].publish(msg)
        until(lambda: all(len(msgs) == 2 for msgs in seen.values()))
        self.assertEqual(seen, {f: [msg, msg] for f, msg in flows.items()})
        self.assertEqual(rx.recv(4096), header.pack(1, 0) + g.central_map_captures[1][0])

        # Use original health fanout, bound envelope encoder and per-robot guards.
        latched = qos(g.wires['C'].specs[33])
        delivered = {1: seen[33], 2: [], 3: []}
        for robot in (2, 3):
            topic = f'/tb{robot}/shared_navigation/link_map'
            observer.create_subscription(OccupancyGrid, topic, delivered[robot].append, latched)
            pub = c.create_publisher(OccupancyGrid, topic, latched)
            until(lambda: pub.get_subscription_count() > 0)
            grid.info.map_load_time.sec = robot
            pub.publish(grid)
        until(lambda: all(delivered.values()))
        for robot, messages in delivered.items():
            self.assertEqual({m.info.map_load_time.sec for m in messages}, {robot})

        self.bursts(g, c, until)
        self.actions(g, c, r, until)
        frames = g.delay_queue.rows
        self.assertEqual({row['tcp_channel'] for row in frames}, {0, 1, 2, 3})
        evidence = dict(records=g.records, mode=g.mode, failure=g.failure, hub_deliveries=g.hub.deliveries)
        queue = dict(schema='ros-local-wall-delay-fifo-v1', delay_ns=g.delay_queue.delay_ns, frames=frames,
                     close=dict(admitted_frames_pending=len(g.delay_queue.pending)+len(g.direct)))
        check_tcp(evidence)
        check_fifo(evidence, queue, g.session_id)

        # Negative graph cases run after normal traffic, without commanding a real stop.
        other = r.create_subscription(Plan, '/tb2/plan', lambda msg: None, 10)
        until(lambda: 'cross-robot' in str(gateway.graph_issue(g)))
        r.destroy_subscription(other)
        forbidden = r.create_subscription(OccupancyGrid, '/merge_map', lambda msg: None, 10)
        until(lambda: 'forbidden robot input' in str(gateway.graph_issue(g)))
        r.destroy_subscription(forbidden)
        writer = r.create_publisher(Plan, '/tb2/plan', 10)
        until(lambda: 'cross-robot' in str(gateway.graph_issue(g)))
        r.destroy_publisher(writer)
        duplicate = c.create_publisher(Plan, '/tb1/plan', 10)
        until(lambda: 'unexpected publisher' in str(gateway.graph_issue(g)))
        with patch.object(g, 'fail') as fail:
            g.check_graph()
            fail.assert_called_once()
        c.destroy_publisher(duplicate)
        # A real broken link must latch the original stop, with no local fallback.
        g.delay_queue.tcp.sockets[1][1].shutdown(socket.SHUT_RDWR)
        pubs[34].publish(Plan())
        until(lambda: g.failure)
        self.assertIn('MR3 transport', g.failure)
        self.assertTrue(all(stop.guard.fault for stop in g.guards.values()))
        until(lambda: inhibited)
        self.assertTrue(inhibited[0].data)
        self.assertEqual(len(seen[34]), 2)
        print('C91/R92 PASS: TCP suspend/resume 34,33,89,95; broken TCP stops; T98 C91; per-robot maps; three masks and '
              'guards; Action 220–228 including held goal; duplicate and cross-robot endpoints detected')

    def bursts(self, g, c, until):
        from array import array
        from bound_peer import BatchBinding, decode_envelope
        from rclpy.duration import Duration
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String, UInt8MultiArray
        from . import ports

        car = ports.domain_node('robot_port', 95, '/tb3')
        sim = ports.Node('test_ports',context=g.r.context)
        g.executors[1].add_node(sim)
        executor = SingleThreadedExecutor(context=car.context)
        executor.add_node(car)
        port = ports.RobotPort(sim, car, 'tb3',status_history=True)
        health = c.create_publisher(String, '/peer_keepout_state', 1)
        masks = {r: c.create_publisher(UInt8MultiArray, f'/net01/{r}/peer_mask_bound', ports.MASK)
                 for r in ('tb1','tb2','tb3')}
        binding = BatchBinding(lambda r,b: masks[r].publish(UInt8MultiArray(data=array('B',b))), 7)
        legacy = []
        c.create_subscription(UInt8MultiArray, '/net01/tb3/peer_mask_bound', legacy.append, ports.LATCHED)
        until(lambda: health.get_subscription_count() == 3 and masks['tb3'].get_subscription_count() == 2
              and all(p.get_subscription_count() for p in masks.values())
              and g.bound_r.publishers[3].get_subscription_count() > 0)
        grid = ports.OccupancyGrid()
        grid.header.frame_id = 'odom'
        grid.info.width = grid.info.height = 400
        grid.info.resolution = .05
        stamps = dict.fromkeys(masks, 0.)

        def publish(seq, odom=stamps):
            grid.header.stamp.nanosec = seq
            grid.data = array('b',[seq])*160000
            for robot in masks:
                binding.mask(robot, grid)
            state = String(data=json.dumps(dict(ready=True, generated_sim=0., sequence=seq,
                                                odom_stamps=odom, correction_stamps=stamps)))
            health.publish(state)
            binding.health(state)

        try:
            # Broadcast before the HQ reader exists. The robot port, D0 and
            # late transient-local subscriber must all see the same transform.
            from .relay import broadcast_calibration
            relay = ports.Node('shared_navigation_relay',context=car.context,namespace='/tb3',
                cli_args=['--ros-args','-p','use_sim_time:=true','-r','/tf_static:=tf_static'])
            try:
                source = broadcast_calibration(relay,dict(name='tb3',x=-2.625,y=-1.925,yaw=0.))
                self.assertEqual(source.pub_tf.qos_profile.depth,1)
                self.assertEqual(source.pub_tf.qos_profile.durability,ports.DurabilityPolicy.TRANSIENT_LOCAL)
                self.assertEqual(car.count_publishers('/tf_static'),0)
                until(lambda: source.pub_tf.get_subscription_count()>0)
                deadline = time.monotonic()+2
                while not port.stats['to_sim']['/tb3/tf_static']:
                    self.assertLess(time.monotonic(),deadline)
                    executor.spin_once(timeout_sec=.05)
                until(lambda: any(row['flow']==64 for row in g.wires['C'].delivered))
                observed = []
                c.create_subscription(ports.TFMessage,'/tb3/tf_static',observed.append,ports.STATIC)
                until(lambda: observed)
                tf, = observed[0].transforms
                self.assertEqual((tf.header.frame_id,tf.child_frame_id,ports.stamp_ns(tf.header.stamp)),
                                 ('merge_map','map',0))
                p,q = tf.transform.translation,tf.transform.rotation
                self.assertEqual((p.x,p.y,p.z,q.x,q.y,q.z,q.w),(-2.625,-1.925,0.,0.,0.,0.,1.))
            finally:
                relay.destroy_node()

            # Both readers see the same publisher. Do not spin until all seven
            # full-size batches have arrived in the DDS history.
            for seq in range(1,8):
                publish(seq)
            for pub in masks.values():
                self.assertTrue(pub.wait_for_all_acked(Duration(seconds=2)))
            until(lambda: len(g.bound_r.received) == 21 and legacy
                  and len(port.stats['mask_cdr_sha256']) == 7 and all(s.guard.health for s in g.guards.values()))
            self.assertEqual([decode_envelope(bytes(m.data),'tb3',7)[0]['bound_state']['sequence']
                              for m in legacy], [7])
            self.assertEqual([r['sequence'] for r in g.records if r['kind']=='tb_t98_mask_ingress'
                              and r['robot']=='tb3'], list(range(1,8)))
            self.assertEqual(port.stats['mask_cdr_sha256'],
                             [r['mask_cdr_sha256'] for r in binding.records if r['robot']=='tb3'])
            publish(8, dict.fromkeys(masks,-.8))
            until(lambda: len(g.bound_r.received)==24)
            self.assertTrue(all(not r['accepted'] for r in g.bound_r.received[-3:]))
            publish(9)
            until(lambda: all(s.guard.health['sequence']==9 for s in g.guards.values())
                  and len(port.stats['mask_cdr_sha256'])==8)
            self.assertEqual(port.stats['mask_cdr_sha256'][-1],binding.records[-1]['mask_cdr_sha256'])

            # Hold the gateway executor while the port forwards more than the
            # old ten feedback samples, then compare complete CDRs in order.
            typ = ports.NavigateToPose.Impl.FeedbackMessage
            feedback = car.create_publisher(typ, '/tb3/'+ports.ACTION+'feedback', 10)
            until(lambda: feedback.get_subscription_count() and g.r.count_publishers(feedback.topic_name))
            for n in range(20):
                msg = typ()
                msg.feedback.distance_remaining = float(n)
                feedback.publish(msg)
                executor.spin_once(timeout_sec=.5)
            until(lambda: sum(r['kind']=='action_CDR_capture' and r['flow']==266 for r in g.records)==20)
            self.assertEqual([d for _,d in port.stats['feedback_publications']],
                             [r['cdr_sha256'] for r in g.records if r['kind']=='action_CDR_capture' and r['flow']==266])

            # tbp20125: CANCELING followed by CANCELED in one gateway
            # executor turn. The old depth-one reader sees only the latter.
            from action_msgs.msg import GoalStatus, GoalStatusArray
            channel = '/tb3/'+ports.ACTION+'status'
            producer = car.create_publisher(GoalStatusArray,channel,ports.qos_profile_action_status_default)
            legacy_status = []
            sim.create_subscription(GoalStatusArray,channel,legacy_status.append,
                                    ports.qos_profile_action_status_default)
            until(lambda: producer.get_subscription_count() and sim.count_subscribers(channel)>=3)
            for code in (3,5):
                producer.publish(GoalStatusArray(status_list=[GoalStatus(status=code)]))
            self.assertTrue(producer.wait_for_all_acked(Duration(seconds=2)))
            for _ in range(2):
                executor.spin_once(timeout_sec=.5)
            published = port.stats['status_publications']
            self.assertEqual([r['states'][0][1] for r in published],[3,5])
            def captures():
                return [r['cdr_sha256'] for r in g.records
                        if r['kind']=='action_CDR_capture' and r['flow']==267]
            until(lambda: len(captures())==2 and legacy_status)
            self.assertEqual([m.status_list[0].status for m in legacy_status],[5])
            self.assertEqual([r['cdr_sha256'] for r in published],captures())
        finally:
            g.executors[1].remove_node(sim)
            sim.destroy_node()
            executor.shutdown(timeout_sec=0)
            car.destroy_node()
            car.context.shutdown()

    def actions(self, g, c, r, until):
        from action_msgs.msg import GoalStatusArray
        from action_wire import SERVICES
        from nav2_msgs.action import NavigateToPose
        from rclpy.qos import qos_profile_action_status_default

        prefix = '/tb1/navigate_to_pose/_action/'
        received = []

        def backend(request, response):
            received.append(request)
            if hasattr(response, 'accepted'):
                response.accepted = True
            return response

        clients = {}
        for offset, typ, name in SERVICES:
            r.create_service(typ, prefix + name, backend)
            clients[offset] = c.create_client(typ, prefix + name)
        feedback = r.create_publisher(NavigateToPose.Impl.FeedbackMessage, prefix + 'feedback', 10)
        status = r.create_publisher(GoalStatusArray, prefix + 'status', qos_profile_action_status_default)
        feedback_rx, status_rx = [], []
        c.create_subscription(NavigateToPose.Impl.FeedbackMessage, prefix + 'feedback', feedback_rx.append, 10)
        c.create_subscription(GoalStatusArray, prefix + 'status', status_rx.append, qos_profile_action_status_default)
        wire = g.action_r[1]
        until(wire.backend_is_ready)
        guard = g.guards[1].guard
        guard.control_state(dict(session_id=7, mode='RUN', failure=None))
        self.assertTrue(guard.arm())
        wire.poll_readiness()
        until(lambda: all(client.service_is_ready() for client in clients.values()))
        for offset in (0, 4, 2):
            request = clients[offset].srv_type.Request()
            goal = request.goal_info if offset == 4 else request
            goal.goal_id.uuid = list(range(16))
            future = clients[offset].call_async(request)
            if offset == 0:
                with patch.object(g.delay_queue.tcp, 'transfer', return_value=None):
                    until(lambda: any(row['flow'] == 220 for row in g.delay_queue.rows))
                    end = time.monotonic() + .1
                    until(lambda: time.monotonic() >= end)
                    self.assertFalse(received)
                    self.assertFalse(future.done())
            until(future.done)
            self.assertIsNotNone(future.result())
            self.assertEqual(received[-1], request)
        feedback.publish(NavigateToPose.Impl.FeedbackMessage())
        status.publish(GoalStatusArray())
        until(lambda: feedback_rx and status_rx)
        self.assertTrue(set(range(220, 229)) <= {item['flow'] for item in g.delay_queue.rows})
        self.assertEqual([row['flow'] for row in g.records
                          if row['kind'] == 'tb_t98_action_request' and row['forwarded']], [220, 224, 222])
        self.assertIsNone(gateway.graph_issue(g))
        foreign = c.create_service(NavigateToPose.Impl.SendGoalService, prefix + 'send_goal', backend)
        until(lambda: 'unexpected Action server' in str(gateway.graph_issue(g)))
        c.destroy_service(foreign)
        duplicate = c.create_publisher(GoalStatusArray, prefix + 'status', qos_profile_action_status_default)
        until(lambda: 'unexpected publisher' in str(gateway.graph_issue(g)))
        c.destroy_publisher(duplicate)
