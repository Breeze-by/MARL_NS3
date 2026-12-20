"""Waffle D0 gateway and passive T98 mirror. No reference or evaluator here."""
import os
from pathlib import Path
import socket
from struct import Struct
import sys
import time
from unittest.mock import patch

if __name__ == '__main__':
    sys.path.insert(1, str(Path(__file__).resolve().parents[2]))
from tools.tb_t98.protocol import Loopback, ROUTES, check_route
from tools.tb_t98.motion import REVISION
from tools.tb_t98.cadence import HQ_REVISION


HEADER = Struct('!QQ')  # Zero-based retained CDR index, capture-node ROS clock.


def graph_issue(gateway):
    from rclpy.node import NodeNameNonExistentError

    # A listener (bag, observer) is harmless. A second writer or server
    # could bypass the gateway. Action endpoints appear only while ready.
    for node, topics in gateway.destination_topics:
        owner = node.get_name(), node.get_namespace()
        for topic in topics:
            writers = node.get_publishers_info_by_topic(topic)
            if len(writers) > 1 or any((w.node_name, w.node_namespace) != owner for w in writers):
                return f'unexpected publisher on {topic}: {[w.node_name for w in writers]}'
    c = gateway.c
    central = c.get_name(), c.get_namespace()
    nodes = c.get_node_names_and_namespaces()
    if nodes.count(central) > 1:
        return 'duplicate central gateway node'
    for name, namespace in nodes:
        if (name, namespace) == central:
            continue
        try:
            services = c.get_service_names_and_types_by_node(name, namespace)
        except NodeNameNonExistentError:
            continue
        for service, _ in services:
            if service.startswith(gateway.action_prefixes):
                return f'unexpected Action server {namespace}/{name} on {service}'
    robots = {'tb1', 'tb2', 'tb3'}
    forbidden = {'/scan', '/gazebo/model_states', '/gazebo/link_states',
                 '/merge_map', '/net01/controller_records'}
    r = gateway.r
    for name, namespace in r.get_node_names_and_namespaces():
        owner = namespace.split('/')[1]
        if owner not in robots:
            continue
        try:
            readers = r.get_subscriber_names_and_types_by_node(name, namespace)
            writers = r.get_publisher_names_and_types_by_node(name, namespace)
            actions = [(service, types) for service, types in r.get_client_names_and_types_by_node(name, namespace)
                       if '/_action/' in service]
        except NodeNameNonExistentError:
            continue  # Node exited between the two graph snapshots.
        for topic, _ in readers:
            if topic in forbidden:
                return f'forbidden robot input {namespace}/{name} <- {topic}'
        for topic, _ in readers + writers + actions:
            peer = topic.split('/')[1]
            if peer in robots and peer != owner:
                return f'cross-robot endpoint {namespace}/{name} on {topic}'
    return None


def mirror(retain, sender):
    def retain_and_send(node, body, row):
        retain(node, body, row)
        if sender.fileno() < 0:
            return
        header = HEADER.pack(len(node.central_map_captures) - 1, row['capture_node_sim_ns'])
        try:
            sender.sendmsg([header, body], [], socket.MSG_DONTWAIT)
        except OSError as exc:
            # Never block or retry a gateway callback. EOF fails the observer's run.
            sender.close()
            node.record('t98_mirror_error', detail=str(exc))
    return retain_and_send


def verified_mask_cdr(packet, robot, session):
    """Validate the original envelope and header, then publish its original CDR."""
    from bound_peer import decode_bound

    binding, _ = decode_bound(packet, robot, session)
    # Re-serializing the typed OccupancyGrid need not preserve padding bytes.
    return binding, packet[-binding['mask_cdr_bytes']:]


def d0_gateway(sender, motion_revision=None, hq_revision=None):
    import action_wire
    import bound_mask_wire
    from action_wire import SERVICES
    from bound_peer import decode_envelope
    import rclpy
    from rclpy.serialization import deserialize_message
    from ros_delay_gateway import ROSDelayGateway
    from ros_delay_runtime import WallDelayFIFO
    import topic_wire
    from tools.tb_t98.secure_dds import domain_security
    from tools.tb_t98.transport import TRANSPORT
    from tools.tb_t98.transport_qos import FEEDBACK, MASK, STATUS
    from delivery_guard import LocalStop
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import Bool
    from tools.tb_t98.map_identity import grid_identity

    class LatchedStop(LocalStop):
        def __init__(self, node, robot, session_id, **options):
            super().__init__(node,robot,session_id,**options)
            self.inhibit = node.create_publisher(Bool,f'/tb{robot}/motion_stop',1)

        def stop(self, reason, *, publish_fault=True):
            if self.guard.armed or self.guard.halted:
                self.inhibit.publish(Bool(data=True))
            super().stop(reason,publish_fault=publish_fault)

    requests = {offset: typ.Request for offset, typ, _ in SERVICES}

    class SocketFIFO(WallDelayFIFO):
        def __init__(self, owner):
            super().__init__(0)
            self.owner = owner
            self.tcp = Loopback(owner.session_id)

        def admit(self, frame, capture_ns, sim_ns):
            packet = self.tcp.encode(frame)
            super().admit(frame, capture_ns, sim_ns)
            # Retain the original admission record only for audit. The
            # destination frame must be decoded from the receiving socket.
            self.pending[-1] = (packet, self.rows[-1])

        def release_due(self, now_ns, sim_ns, phase):
            ready = []
            while self.pending and self.owner.failure is None:
                packet, row = self.pending[0]
                if row['due_monotonic_ns'] > now_ns:
                    break
                try:
                    frame = self.tcp.transfer(packet, row)
                except (OSError, ValueError) as exc:
                    self.owner.fail(f'MR3 transport: {exc}')
                    break
                if frame is None:
                    break
                self.pending.popleft()
                released = time.monotonic_ns()
                row.update(release_monotonic_ns=released, release_sim_ns=sim_ns, release_phase=phase,
                           injected_hold_ns=released-row['capture_monotonic_ns'],
                           release_overshoot_ns=released-row['due_monotonic_ns'])
                ready.append(frame)
            return ready

    class WaffleGateway(ROSDelayGateway):
        retain_central_map = mirror(ROSDelayGateway.retain_central_map, sender)

        def __init__(self, *args, **kwargs):
            init = rclpy.init
            if motion_revision == REVISION:
                kwargs['guardian_factory'] = LatchedStop

            def secure_init(*args, domain_id, **kwargs):
                with domain_security(domain_id):
                    return init(*args, domain_id=domain_id, **kwargs)

            with patch.object(rclpy, 'init', secure_init):
                super().__init__(*args, **kwargs)
            if self.delay_queue.delay_ns != 0:
                raise ValueError('MR3 requires the D0 profile')
            self.delay_queue = SocketFIFO(self)
            self.hub.receive = lambda *_: self.fail('Unexpected native business frame in D0')
            self.record('tb_t98_tcp_connected', schema='MR3/1', links=self.delay_queue.tcp.links)

        def _close(self):
            try:
                return super()._close()
            finally:
                self.delay_queue.tcp.close()

        def install_wires(self):
            domains = self.c.context.get_domain_id(), self.r.context.get_domain_id()
            if domains != (91, 92) or self.central_map_captures is None:
                raise ValueError('D0 requires central capture in C91 and robot domain R92')
            # Filter before endpoint creation, including the unused cmd_vel flows.
            specs = topic_wire.flows(runtime=True, shared_navigation=True)
            topics = {flow: spec for flow, spec in specs.items() if flow in ROUTES}
            # ActionWire constructs the R92 subscriptions now. Its C91
            # publishers are created later with the unchanged Action QoS.
            status_qos = STATUS if hq_revision else action_wire.qos_profile_action_status_default
            with (patch.object(topic_wire, 'flows', return_value=topics),
                  patch.object(bound_mask_wire, 'QoSProfile', return_value=MASK),
                  patch.object(action_wire, 'qos_profile_action_status_default', status_qos),
                  patch.object(action_wire, 'QoSProfile', return_value=FEEDBACK)):
                super().install_wires()
            self.action_prefixes = tuple(self.action_c.name(r) + '/_action/' for r in self.action_r)
            central = [pub.topic_name for pub in self.wires['C'].publishers.values()]
            central.extend(prefix + topic for prefix in self.action_prefixes for topic in ('feedback', 'status'))
            self.destination_topics = [
                (self.c, central),
                (self.r, [pub.topic_name for pub in (*self.wires['R'].publishers.values(),
                                                      *self.bound_r.publishers.values())])]
            self.record('tb_t98_routes_installed', transport=TRANSPORT,
                        central_domain=domains[0], robot_domain=domains[1], routes=ROUTES,
                        mask_depth=MASK.depth, feedback_depth=FEEDBACK.depth,
                        hq_revision=hq_revision, status_depth=status_qos.depth,
                        motion_revision=motion_revision)
            self.graph_timer = self.r.create_timer(1., self.check_graph)

        def check_graph(self):
            try:
                self.delay_queue.tcp.check_connections()
            except (OSError, ValueError) as exc:
                self.fail(f'MR3 transport: {exc}')
                return
            issue = graph_issue(self)
            self.record('tb_t98_graph_checked', issue=issue)
            if issue:
                self.fail(issue)

        def send(self, sender, receiver, flow, body, rpc_id=0, source_stamp_ns=0):
            check_route(sender, receiver, flow, rpc_id, self.session_id)
            if motion_revision and flow in (33,53,73):
                self.wires['C'].captured[-1]['grid_identity'] = grid_identity(
                    deserialize_message(body, OccupancyGrid))
            before = self.direct_sequence
            super().send(sender, receiver, flow, body, rpc_id, source_stamp_ns)
            if flow in (30, 50, 70) and self.direct_sequence != before:
                binding, _ = decode_envelope(body, f'tb{receiver}', self.session_id)
                self.record('tb_t98_mask_ingress', robot=binding['robot'], native_id=self.direct_sequence,
                            sequence=binding['bound_state']['sequence'],
                            mask_cdr_sha256=binding['mask_cdr_sha256'])

        def receive(self, meta, body, rpc):
            flow, robot = meta['flow'], meta['receiver']
            check_route(meta['sender'], robot, flow, rpc, self.session_id)
            if meta.get('backend') != 'ROS_LOCAL_WALL_DELAY_FIFO' or meta.get('session_id') != self.session_id:
                raise ValueError('D0 accepts only MR3 frames for this session')
            if flow < 200 or robot == 0 or self.failure is not None:
                return super().receive(meta, body, rpc)
            action = self.action_r[robot]
            before = action.forwarded_requests
            super().receive(meta, body, rpc)
            offset = flow % 20
            request = deserialize_message(body, requests[offset])
            goal = request.goal_info if offset == 4 else request
            self.record('tb_t98_action_request', flow=flow, rpc_id=rpc,
                        uuid=bytes(goal.goal_id.uuid).hex(), forwarded=action.forwarded_requests > before)

    return WaffleGateway


def main():
    repo = Path(__file__).resolve().parents[2]
    production = repo / 'net01e/followup01'
    sender = socket.socket(fileno=int(sys.argv.pop(1)))
    sender.set_inheritable(False)
    sys.argv[0] = str(production / 'production_gateway.py')
    sys.path[:1] = [str(production), str(repo / 'net01'), str(repo)]
    import production_gateway
    with sender:
        if sys.argv[1:2] == ['--transport']:
            import bound_mask_wire
            import ros_delay_gateway
            from execution_profile import WALL_TRANSPORT_PROFILE_ID
            from tools.tb_t98.transport import TRANSPORT
            if (sys.argv[2] != TRANSPORT or os.environ['NET01_DIRECT_REFERENCE'] != '0'
                    or os.environ['NET01_MODE'] != 'A' or os.environ['NET01_ROS_DELAY_WALL_MS'] != '0'
                    or os.environ['NET01_EXECUTION_PROFILE'] != WALL_TRANSPORT_PROFILE_ID):
                raise ValueError('D0 gateway and runtime disagree')
            del sys.argv[1:3]
            motion_revision = None
            if sys.argv[1:2] == ['--motion-revision']:
                if sys.argv[2] != REVISION:
                    raise ValueError('Unknown Waffle motion revision')
                motion_revision = sys.argv[2]
                del sys.argv[1:3]
            hq_revision = None
            if sys.argv[1:2] == ['--hq-revision']:
                if sys.argv[2] != HQ_REVISION:
                    raise ValueError('Unknown Waffle HQ revision')
                hq_revision = sys.argv[2]
                del sys.argv[1:3]
            with (patch.object(ros_delay_gateway, 'ROSDelayGateway', d0_gateway(sender,motion_revision,hq_revision)),
                  patch.object(bound_mask_wire, 'decode_bound', verified_mask_cdr)):
                return production_gateway.main()
        if os.environ['NET01_DIRECT_REFERENCE'] != '1':
            raise ValueError('Only historical A0 may omit the transport selector')
        from comparison_direct_gateway import ComparisonDirectReferenceGateway as Direct
        with patch.object(Direct, 'retain_central_map', mirror(Direct.retain_central_map, sender)):
            return production_gateway.main()


if __name__ == '__main__':
    raise SystemExit(main())
