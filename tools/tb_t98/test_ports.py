"""Real ROS 2 domains, synthetic endpoints only. No Gazebo, Nav2 or robot motion."""
from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest

from . import test_gateway
from .cadence import HQ_REVISION
from .motion import REVISION


class RobotPortsTest(unittest.TestCase):
    def test_isolated_data_and_action_services(self):
        test_gateway.GatewayTests.isolated(
            'from tools.tb_t98.test_ports import RobotPortsTest; RobotPortsTest().exercise()')

    def exercise(self):
        try:
            self.start()
            self.exchange()
        finally:
            self.doCleanups()

    def start(self):
        from . import ports
        from .secure_dds import ROOT, create
        create(ROOT)
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.executors = []
        self.sim = self.node('test_supervisor',92)
        self.cars = {r:self.node('slam_toolbox',d,'/'+r) for r,d in ports.ROBOT_DOMAINS.items()}
        self.states = []
        self.sim.create_subscription(ports.String,ports.STATE,lambda m:self.states.append(json.loads(m.data)),1)
        business = self.path/'config.json'
        business.write_text(json.dumps(dict(network=dict(session_id=101),
            tb_t98=dict(robot_domains=ports.ROBOT_DOMAINS,transport=ports.TRANSPORT,
                        motion_revision=REVISION,decision_period_s=2,hq_revision=HQ_REVISION))))
        env = dict(os.environ, EXP02_READY=str(business), BASE01_RUN_DIR=str(self.path),
                   NET01_SESSION_ID='101', ROS_DOMAIN_ID='92')
        self.child = subprocess.Popen([sys.executable,'-B',ports.__file__],env=env)
        self.addCleanup(self.stop)
        self.until(lambda: self.states and all(f'/{r}/slam_toolbox' in s['nodes']
            for r,s in self.states[-1]['robots'].items()))
        self.assertEqual({r:s['domain'] for r,s in self.states[-1]['robots'].items()},ports.ROBOT_DOMAINS)

    def node(self,name,domain,namespace='/'):
        from . import ports
        from rclpy.executors import SingleThreadedExecutor
        node = ports.domain_node(name,domain,namespace)
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        self.executors.append(executor)
        self.addCleanup(node.context.shutdown)
        self.addCleanup(node.destroy_node)
        self.addCleanup(executor.shutdown,0)
        return node

    def until(self,predicate):
        end = time.monotonic()+10
        while not predicate():
            if self.child is not None:
                self.assertIsNone(self.child.poll(),'Port process exited')
            self.assertLess(time.monotonic(),end,'Missing ROS discovery or reply')
            for executor in self.executors:
                executor.spin_once(timeout_sec=.002)

    def stop(self):
        if self.child is not None:
            self.child.send_signal(signal.SIGINT)
            self.assertEqual(self.child.wait(timeout=8),0)
            self.child = None

    def exchange(self):
        from . import ports
        from gazebo_msgs.msg import ModelStates
        from geometry_msgs.msg import TransformStamped
        scans, maps, sent = defaultdict(list), defaultdict(list), []
        for robot,node in self.cars.items():
            scan, grid = f'/{robot}/scan', f'/{robot}/map'
            node.create_subscription(ports.LaserScan,scan,scans[robot].append,10)
            self.sim.create_subscription(ports.OccupancyGrid,grid,maps[robot].append,ports.LATCHED)
            sent.append((self.sim.create_publisher(ports.LaserScan,scan,10),ports.LaserScan()))
            sent.append((node.create_publisher(ports.OccupancyGrid,grid,ports.LATCHED),ports.OccupancyGrid()))
            for _,msg in sent[-2:]:
                msg.header.frame_id = robot
        self.until(lambda: all(pub.get_subscription_count() for pub,_ in sent)
                   and all(node.count_publishers(f'/{r}/scan') for r,node in self.cars.items()))
        for pub,msg in sent:
            pub.publish(msg)
        self.until(lambda: all(scans[r] and maps[r] for r in self.cars))
        for r,node in self.cars.items():
            self.assertEqual([m.header.frame_id for m in scans[r]+maps[r]],[r,r])
            for topic in ('/gazebo/model_states','/merge_map','/net01/controller_records','/scan',
                          *(f'/{other}/scan' for other in self.cars if other != r)):
                self.assertEqual(node.count_publishers(topic),0)

        car = self.cars['tb1']
        traffic = defaultdict(list)
        for n,tag in [(self.sim,'sim'),(car,'robot')]:
            n.create_subscription(ports.TFMessage,'/tb1/tf',traffic[tag].append,100)
        def transform(parent,child):
            t = TransformStamped(child_frame_id=child)
            t.header.frame_id = parent
            return t
        odom = self.sim.create_publisher(ports.TFMessage,'/tb1/tf',100)
        correction = car.create_publisher(ports.TFMessage,'/tb1/tf',100)
        self.until(lambda: min(odom.get_subscription_count(),correction.get_subscription_count())>=2)
        odom.publish(ports.TFMessage(transforms=[transform(*ports.ODOM_EDGE),transform('foreign','base')]))
        correction.publish(ports.TFMessage(transforms=[transform('map','odom')]))
        self.until(lambda: all(len(traffic[key])>=2 for key in ('sim','robot')))
        self.assertCountEqual([t.header.frame_id for m in traffic['robot'] for t in m.transforms],['odom','map'])
        self.exercise_management(car)
        self.exercise_services(car)
        self.assertTrue(all(s['graph_issue'] is None for s in self.states[-1]['robots'].values()))
        # Check three real robot domains, not synthetic vehicle names in the
        # simulator domain. No foreign publishers are needed for detection.
        car.create_subscription(ports.NavPath, '/tb2/plan', lambda msg: None, 10)
        self.cars['tb2'].create_subscription(ModelStates, '/gazebo/model_states', lambda msg: None, 10)
        self.cars['tb3'].create_publisher(ports.OccupancyGrid,'/tb3/peer_keepout_mask',ports.LATCHED)
        self.until(lambda: all(s['graph_issue'] for s in self.states[-1]['robots'].values()))
        issues = {r:s['graph_issue'] for r,s in self.states[-1]['robots'].items()}
        self.assertEqual(issues, {'tb1':'cross-robot endpoint /tb2/plan',
                                  'tb2':'forbidden endpoint /gazebo/model_states',
                                  'tb3':'unexpected publisher on /tb3/peer_keepout_mask'})
        self.stop()
        self.until(lambda: sent[0][0].get_subscription_count()==0 and car.count_publishers('/tb1/scan')==0)
        report = json.loads((self.path/'robot-ports.json').read_text())['robots']
        self.assertEqual({r:s['graph_issue'] for r,s in report.items()},issues)
        stats = report['tb1']
        self.assertEqual(stats['status_depth'],ports.STATUS.depth)
        self.assertGreater(stats['motion']['blocked'],0)
        self.assertEqual(stats['motion']['forwarded'],1)
        self.assertIsNone(stats['motion']['fault'])
        self.assertEqual((stats['to_robot']['/tb1/tf'],stats['to_sim']['/tb1/tf']),(1,1))
        self.assertEqual(stats['requests'],stats['responses'])
        self.assertEqual({call['uuid'] for call in stats['action_calls']},{bytes(range(16)).hex()})
        self.assertCountEqual([c['service'] for c in stats['action_calls']],
                              ['/tb1/'+ports.ACTION+s for s in ('send_goal','get_result','cancel_goal')])

    def exercise_management(self,car):
        from . import ports
        def manage(req,res):
            res.success = req.command == ports.ManageLifecycleNodes.Request.STARTUP
            return res
        def state(req,res):
            res.current_state.label = 'active'
            return res
        def parameters(req,res):
            from rcl_interfaces.msg import ParameterValue
            res.values = [ParameterValue(type=3,double_value=.75)]
            return res
        def proxy(suffix,callback):
            typ = ports.SERVICES[suffix]
            name = '/tb1/'+suffix
            car.create_service(typ,name,callback)
            client = self.sim.create_client(typ,name)
            self.until(client.service_is_ready)
            return client
        def call(client,request):
            future = client.call_async(request)
            self.until(future.done)
            return future.result()
        lifecycle = proxy('lifecycle_manager_navigation/manage_nodes',manage)
        command = ports.ManageLifecycleNodes.Request
        self.assertTrue(call(lifecycle,command(command=command.STARTUP)).success)
        self.assertFalse(call(lifecycle,command(command=command.PAUSE)).success)
        state_client = proxy('controller_server/get_state',state)
        self.assertEqual(call(state_client,ports.GetState.Request()).current_state.label,'active')
        params = proxy('slam_toolbox/get_parameters',parameters)
        req = ports.GetParameters.Request(names=['loop_match_minimum_response_fine'])
        self.assertEqual(call(params,req).values[0].double_value,.75)

    def exercise_services(self,car):
        from . import ports
        from rclpy.task import Future
        from std_msgs.msg import Bool
        prefix = '/tb1/'+ports.ACTION
        clients = {k:self.sim.create_client(ports.SERVICES[ports.ACTION+k],prefix+k)
                   for k in ('send_goal','get_result','cancel_goal')}
        self.assertFalse(clients['send_goal'].service_is_ready())
        for name in ('feedback','status'):
            typ,qos = ports.TO_SIM[ports.ACTION+name]
            car.create_publisher(typ,prefix+name,qos)
        group = ports.ReentrantCallbackGroup()
        pending = Future()
        seen = []
        def goal(req,res):
            seen.append(bytes(req.goal_id.uuid))
            res.accepted = True
            return res
        async def result(req,res):
            seen.append(bytes(req.goal_id.uuid))
            res.status = await pending
            return res
        def cancel(req,res):
            seen.append(bytes(req.goal_info.goal_id.uuid))
            pending.set_result(5)
            return res
        for k,cb in [('send_goal',goal),('get_result',result),('cancel_goal',cancel)]:
            car.create_service(ports.SERVICES[ports.ACTION+k],prefix+k,cb,callback_group=group)
        self.until(lambda: all(c.service_is_ready() for c in clients.values()))
        clock = self.sim.create_publisher(ports.Clock,'/clock',ports.qos_profile_sensor_data)
        mask = self.sim.create_publisher(ports.OccupancyGrid,'/tb1/peer_keepout_mask',ports.MASK)
        velocity = car.create_publisher(ports.Twist,'/tb1/cmd_vel',10)
        observed, masks, clocks, latched = [], [], [], []
        car.create_subscription(ports.OccupancyGrid,mask.topic_name,masks.append,ports.LATCHED)
        car.create_subscription(ports.Clock,'/clock',clocks.append,ports.qos_profile_sensor_data)
        self.sim.create_subscription(ports.Twist,velocity.topic_name,observed.append,10)
        self.sim.create_subscription(Bool,'/tb1/motion_stop',latched.append,1)
        self.until(lambda: clock.get_subscription_count()==3 and mask.get_subscription_count()
                   and velocity.get_subscription_count() and self.sim.count_publishers(velocity.topic_name)
                   and car.count_publishers(mask.topic_name) and car.count_publishers('/clock'))
        stamp = ports.Clock()
        stamp.clock.sec = 25
        grid = ports.OccupancyGrid()
        grid.header.stamp = stamp.clock
        grid.header.frame_id = 'odom'
        mask.publish(grid)
        self.until(lambda: masks)
        clock.publish(stamp)
        self.until(lambda: clocks)

        def command(expected):
            before = len(observed)
            msg = ports.Twist()
            msg.linear.x = .15
            velocity.publish(msg)
            self.until(lambda: len(observed) > before)
            self.assertEqual(observed[-1].linear.x,expected)

        command(0.)  # No delivered goal.
        request = ports.NavigateToPose.Impl.SendGoalService.Request()
        request.goal_id.uuid = list(range(16))
        request.goal.pose.header.stamp.sec = 25
        request.goal.pose.header.stamp.nanosec = 10_000_000
        accepted = clients['send_goal'].call_async(request)
        self.until(accepted.done)
        self.assertTrue(accepted.result().accepted)
        command(.15)
        end = clients['get_result'].call_async(ports.NavigateToPose.Impl.GetResultService.Request(goal_id=request.goal_id))
        self.until(lambda: len(seen)==2)
        stop = ports.CancelGoal.Request()
        stop.goal_info.goal_id = request.goal_id
        cancelled = clients['cancel_goal'].call_async(stop)
        self.until(lambda: cancelled.done() and end.done())
        self.assertEqual(end.result().status,5)
        self.assertEqual(seen,[bytes(range(16))]*3)
        self.until(lambda: not observed[-1].linear.x)
        command(0.)  # Canceled goal, no next goal received.
        self.assertFalse(latched)
