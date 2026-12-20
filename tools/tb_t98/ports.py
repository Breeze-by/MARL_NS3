"""Explicit Gazebo, supervision and gateway ports between R92 and each Waffle domain."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
from threading import Event, Lock
import time

from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.srv import GetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.serialization import deserialize_message
from rclpy.task import Future
from rclpy.qos import (DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible,
                       qos_profile_action_status_default, qos_profile_sensor_data)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.tb_t98.secure_dds import domain_security
from tools.tb_t98.motion import MotionPermission, motion_period_ns, stamp_ns
from tools.tb_t98.cadence import HQ_REVISION
from tools.tb_t98.transport import ROBOT_DOMAINS, TRANSPORT
from tools.tb_t98.transport_qos import FEEDBACK, MASK, STATUS


STATE = '/net01/robot_ports_state'
NAV_NODES = ('controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'bt_navigator', 'waypoint_follower', 'velocity_smoother')
ACTION = 'navigate_to_pose/_action/'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Topic names below are local to one robot. No wildcard or graph-driven forwarding.
TO_ROBOT = {'/clock': (Clock, qos_profile_sensor_data), 'scan': (LaserScan, 10),
            'joint_states': (JointState, qos_profile_sensor_data), 'odom': (Odometry, 10),
            'tf': (TFMessage, 100), 'peer_keepout_mask': (OccupancyGrid, MASK),
            'peer_keepout_filter_info': (CostmapFilterInfo, LATCHED),
            'shared_navigation/link_map': (OccupancyGrid, LATCHED)}
TO_SIM = {'map': (OccupancyGrid, LATCHED), 'tf': (TFMessage, 100), 'tf_static': (TFMessage, STATIC),
          'plan': (NavPath, 10), 'local_plan': (NavPath, 10), 'cmd_vel': (Twist, 10),
          'local_costmap/costmap': (OccupancyGrid, LATCHED),
          'global_costmap/costmap': (OccupancyGrid, LATCHED),
          'shared_navigation/map': (OccupancyGrid, LATCHED),
          ACTION+'feedback': (NavigateToPose.Impl.FeedbackMessage, FEEDBACK),
          ACTION+'status': (GoalStatusArray, qos_profile_action_status_default)}
SERVICES = {'lifecycle_manager_navigation/manage_nodes': ManageLifecycleNodes,
            'slam_toolbox/get_parameters': GetParameters,
            **{node+'/get_state': GetState for node in NAV_NODES},
            ACTION+'send_goal': NavigateToPose.Impl.SendGoalService,
            ACTION+'get_result': NavigateToPose.Impl.GetResultService,
            ACTION+'cancel_goal': CancelGoal}
ODOM_EDGE = ('odom','base_footprint')
ROBOT_EDGES = {('map','odom'), ('base_link','wheel_left_link'), ('base_link','wheel_right_link')}


def domain_node(name, domain, namespace='/'):
    # Create all participants serially, before starting any executor.
    with domain_security(domain):
        context = Context()
        context.init(args=[], domain_id=domain)
        return Node(name, context=context, namespace=namespace, use_global_arguments=False,
                    enable_rosout=False, start_parameter_services=False)


def bridge(port, source, destination, topic, msg_type, qos, counts, edges=None):
    """Keep original CDR except for dynamic TF, where each edge has one direction."""
    mask = topic == port.prefix+'peer_keepout_mask'
    feedback = topic == port.prefix+ACTION+'feedback'
    status = topic == port.prefix+ACTION+'status'
    if status and 'status_publications' in port.stats:
        qos = STATUS
    # Buffer the R92 ingress. Late Nav2 readers still get only the latest mask.
    pub = destination.create_publisher(msg_type,topic,LATCHED if mask else qos)
    counts[topic] = 0

    def relay(message):
        if edges is not None:
            message.transforms = [t for t in message.transforms
                                  if (t.header.frame_id,t.child_frame_id) in edges]
            if not message.transforms:
                return
        if status:
            states = [(bytes(s.goal_info.goal_id.uuid).hex(),s.status)
                      for s in deserialize_message(message, GoalStatusArray).status_list]
            if port.motion:
                with port.motion_lock:
                    for uuid, code in states:
                        if code in (3,4,5,6):  # canceling or terminal
                            port.motion.cancel(uuid)
        if mask or feedback or status:
            before = time.monotonic_ns()
        pub.publish(message)
        counts[topic] += 1
        if topic == '/clock':
            stamp = deserialize_message(message, Clock).clock
            port.clock_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        elif mask:
            port.stats['mask_cdr_sha256'].append(hashlib.sha256(message).hexdigest())
            port.stats['mask_publish_monotonic_ns'].append(before)
            port.stats['mask_publish_sim_ns'].append(port.clock_ns)
        elif feedback:
            port.stats['feedback_publications'].append([before, hashlib.sha256(message).hexdigest()])
        elif status and 'status_publications' in port.stats:
            port.stats['status_publications'].append(dict(
                sequence=counts[topic], before_ns=before, after_ns=time.monotonic_ns(),
                clock_ns=port.clock_ns, states=states, cdr_sha256=hashlib.sha256(message).hexdigest()))

    return source.create_subscription(msg_type,topic,relay,qos,raw=edges is None)


class PortExecutor(SingleThreadedExecutor):
    def _take_subscription(self, sub):
        # Retain the DDS source timestamp from Humble's original single take.
        if getattr(sub,'motion_command',False):
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)
        return super()._take_subscription(sub)


class RobotPort:
    def __init__(self, sim, robot, name, period_ns=None, status_history=False):
        self.sim, self.robot = sim, robot
        self.prefix = '/'+name+'/'
        self.clock_ns = None  # Last /clock actually forwarded by this port's R92 executor.
        self.stats = dict(domain=robot.context.get_domain_id(), to_robot={}, to_sim={},
                          requests={}, responses={}, action_calls=[], feedback_publications=[],
                          mask_cdr_sha256=[], mask_publish_monotonic_ns=[], mask_publish_sim_ns=[])
        self.motion = None
        if status_history:
            self.stats.update(status_depth=STATUS.depth,status_publications=[])
        if period_ns:
            self.install_motion(period_ns)
        for suffix,(typ,qos) in TO_ROBOT.items():
            topic = suffix if suffix == '/clock' else self.prefix+suffix
            bridge(self,sim,robot,topic,typ,qos,self.stats['to_robot'],{ODOM_EDGE} if suffix=='tf' else None)
        self.subs = {suffix:bridge(self,robot,sim,self.prefix+suffix,typ,qos,self.stats['to_sim'],
                                   ROBOT_EDGES if suffix=='tf' else None)
                     for suffix,(typ,qos) in TO_SIM.items() if not (self.motion and suffix=='cmd_vel')}
        # The R92 supervisor must still be able to cancel while GetResult is pending.
        self.group = ReentrantCallbackGroup()
        self.clients, self.servers = {}, {}
        for suffix,typ in SERVICES.items():
            topic = self.prefix+suffix
            self.clients[suffix] = robot.create_client(typ,topic)
            self.stats['requests'][topic] = self.stats['responses'][topic] = 0
        sim.create_timer(.1,self.refresh_services)

    def install_motion(self, period_ns):
        # Only the robot-side executor can supply accepted motion. Both the
        # R92 service proxy and the robot executor can revoke it.
        self.motion_lock = Lock()
        topic = self.prefix+'cmd_vel'
        self.stats['to_sim'][topic] = 0
        output = self.sim.create_publisher(Twist, topic, 1)
        latch = self.sim.create_publisher(Bool, self.prefix+'motion_stop', 1)
        self.motion = MotionPermission(period_ns, lambda: output.publish(Twist()),
                                       lambda: latch.publish(Bool(data=True)))
        self.stats['motion'] = self.motion.report

        def drive(taken):
            command, info = taken
            with self.motion_lock:
                if self.motion.permit(info['source_timestamp']):
                    output.publish(command)
                else:
                    output.publish(Twist())
                self.stats['to_sim'][topic] += 1

        def clock(message):
            with self.motion_lock:
                self.motion.clock(stamp_ns(message.clock))

        def mask(message):
            with self.motion_lock:
                self.motion.mask_received(stamp_ns(message.header.stamp))

        def halt(message):
            if message.data:
                with self.motion_lock:
                    self.motion.halt()

        def watchdog():
            with self.motion_lock:
                self.motion.check()

        self.robot.create_subscription(Twist,topic,drive,1).motion_command = True
        # Actual DDS takes in the individual car domain, independently of the
        # R92 guard and the port's earlier publish return.
        self.robot.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
        self.robot.create_subscription(OccupancyGrid,self.prefix+'peer_keepout_mask',mask,LATCHED)
        self.sim.create_subscription(Bool,self.prefix+'motion_stop',halt,1)
        self.sim.create_timer(.02,watchdog)

    def refresh_services(self):
        for suffix,client in self.clients.items():
            ready = client.service_is_ready()
            if suffix == ACTION+'send_goal':
                ready = ready and all(self.has_publisher(self.subs[ACTION+k]) for k in ('feedback','status'))
            if ready and suffix not in self.servers:
                self.servers[suffix] = self.open_service(suffix,client)
            elif not ready and suffix in self.servers:
                topic = self.prefix+suffix
                if self.stats['requests'][topic] == self.stats['responses'][topic]:
                    self.sim.destroy_service(self.servers.pop(suffix))

    def has_publisher(self, sub):
        return any(qos_check_compatible(p.qos_profile,sub.qos_profile)[0] != QoSCompatibility.ERROR
                   for p in self.robot.get_publishers_info_by_topic(sub.topic_name))

    def open_service(self, suffix, client):
        topic = self.prefix+suffix

        async def forward(request,response):
            if not client.service_is_ready():
                raise RuntimeError(f'Robot service disappeared: {topic}')
            self.stats['requests'][topic] += 1
            if suffix.startswith(ACTION):
                target = request.goal_info if suffix == ACTION+'cancel_goal' else request
                uuid = bytes(target.goal_id.uuid).hex()
                call = dict(service=topic,uuid=uuid)
                if self.motion:
                    with self.motion_lock:
                        if suffix == ACTION+'cancel_goal':
                            self.motion.cancel(None if not any(target.goal_id.uuid) else uuid)
                        if suffix == ACTION+'send_goal' and not self.motion.request(
                                uuid,stamp_ns(request.goal.pose.header.stamp)):
                            call.update(accepted=False, port_refusal=True)
                            self.stats['action_calls'].append(call)
                            response.accepted = False
                            return response
            # The client and service belong to different executors. Resume
            # only the R92 task, with the actual response from the car.
            reply = Future(executor=self.sim.executor)
            client.call_async(request).add_done_callback(lambda f: reply.set_result(f.result()))
            actual = await reply
            if suffix.startswith(ACTION):
                if suffix == ACTION+'send_goal':
                    call['accepted'] = actual.accepted
                    if self.motion:
                        with self.motion_lock:
                            self.motion.response(uuid,actual.accepted)
                elif suffix == ACTION+'get_result':
                    call['status'] = actual.status
                    if self.motion:
                        with self.motion_lock:
                            self.motion.cancel(uuid)
                else:
                    call['return_code'] = actual.return_code
                self.stats['action_calls'].append(call)
            return actual

        service = self.sim.create_service(SERVICES[suffix], topic, forward, callback_group=self.group)
        reply = service.send_response
        def send_response(response,header):
            reply(response,header)
            self.stats['responses'][topic] += 1
        service.send_response = send_response
        return service

    def graph_issue(self, nodes):
        # Inspect the actual DDS domain, including readers with no publishers.
        # Service clients may exist before their server is discovered.
        other = tuple(f'/{r}/' for r in ROBOT_DOMAINS if f'/{r}/' != self.prefix)
        names = self.robot.get_topic_names_and_types() + self.robot.get_service_names_and_types()
        for name, ns in nodes:
            if (ns+'/').startswith(other):
                return f'foreign robot node {ns}/{name}'
            try:
                names.extend(self.robot.get_client_names_and_types_by_node(name, ns))
            except NodeNameNonExistentError:
                continue  # This node exited during the graph sample.
        for topic, _ in names:
            if topic.startswith(other):
                return f'cross-robot endpoint {topic}'
            if topic in ('/scan', '/contacts', '/merge_map', '/peer_keepout_state',
                         self.prefix+'contacts') or topic.startswith(('/gazebo/', '/net01/')):
                return f'forbidden endpoint {topic}'

        # TF and joint states have intentional local publishers as well.
        owner = self.robot.get_name(), self.robot.get_namespace()
        for suffix in TO_ROBOT.keys() - {'tf', 'joint_states'}:
            topic = suffix if suffix == '/clock' else self.prefix+suffix
            pubs = self.robot.get_publishers_info_by_topic(topic)
            if len(pubs) > 1 or any((p.node_name,p.node_namespace) != owner for p in pubs):
                return f'unexpected publisher on {topic}'
        return None

    def status(self):
        graph = self.robot.get_node_names_and_namespaces()
        nodes = sorted(self.prefix+n for n,ns in graph
                       if ns+'/' == self.prefix and n in (*NAV_NODES,'slam_toolbox'))
        # Keep the first violation visible even if the endpoint disappears
        # before the next supervisor check.
        issue = self.stats.get('graph_issue') or self.graph_issue(graph)
        self.stats['graph_issue'] = issue
        return dict(domain=self.stats['domain'],nodes=nodes,graph_issue=issue,
                    motion_fault=self.motion.report['fault'] if self.motion else None)


def run(directory, session, stop, period_ns=None, status_history=False):
    sim = domain_node('robot_ports',92)
    ports = {name:RobotPort(sim,domain_node('robot_port',domain,'/'+name),name,period_ns,status_history)
             for name,domain in ROBOT_DOMAINS.items()}
    state = dict(session_id=session,sim_domain=sim.context.get_domain_id(),robots={})
    publisher = sim.create_publisher(String,STATE,1)
    def report():
        state.update(monotonic_ns=time.monotonic_ns(),robots={r:p.status() for r,p in ports.items()})
        publisher.publish(String(data=json.dumps(state)))
    sim.create_timer(.5,report)

    # Each executor waits on its own context. Forwarded service futures resume
    # asynchronously in the requesting executor, including terminal replies.
    def spin(node):
        executor = PortExecutor(context=node.context)
        executor.add_node(node)
        try:
            while not stop.is_set():
                executor.spin_once(timeout_sec=.1)
        finally:
            stop.set()
            executor.shutdown(timeout_sec=0)

    nodes = [sim, *(p.robot for p in ports.values())]
    try:
        with ThreadPoolExecutor(max_workers=len(nodes)) as pool:
            list(pool.map(spin,nodes))
    finally:
        for r,port in ports.items():
            state['robots'].setdefault(r,dict(nodes=[])).update(port.stats)
        with (directory/'robot-ports.json').open('x') as stream:
            json.dump(state,stream,indent=2)
        for node in nodes:
            node.destroy_node()
            node.context.shutdown()


def main():
    ready = json.loads(Path(os.environ['EXP02_READY']).read_text())
    session = int(os.environ['NET01_SESSION_ID'])
    if (os.environ['ROS_DOMAIN_ID'] != '92' or ready['network']['session_id'] != session
            or ready['tb_t98']['transport'] != TRANSPORT
            or ready['tb_t98']['robot_domains'] != ROBOT_DOMAINS):
        raise ValueError('Unregistered simulation or robot domain')
    stop = Event()
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:stop.set())
    run(Path(os.environ['BASE01_RUN_DIR']),session,stop,motion_period_ns(ready['tb_t98']),
        ready['tb_t98'].get('hq_revision') == HQ_REVISION)


if __name__ == '__main__':
    main()
