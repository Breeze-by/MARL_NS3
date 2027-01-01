"""Create the real R92 volatile motion readers before unpausing Gazebo."""
import inspect
from pathlib import Path
from shutil import copy2


def prepare_readers(owner):
    import topic_wire
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from unittest.mock import patch

    class BeforeAnchor(MutuallyExclusiveCallbackGroup):
        armed = False

        def can_execute(self, entity):
            return self.armed and super().can_execute(entity)

    gate = BeforeAnchor()
    create = owner.r.create_subscription
    readers = {}
    for flow, spec in topic_wire.flows().items():
        if flow % 20 in (2, 3):
            topic = spec['topic']
            readers[topic] = create(spec['cls'], topic,
                lambda msg, f=flow: owner.wires['R'].capture(f, msg),
                topic_wire.qos(spec), callback_group=gate)
    owner.record('motion_readers_created', topics=sorted(readers))
    install_wires = owner.install_wires

    def reuse(kind, topic, callback, qos, **kwargs):
        if topic not in readers:
            return create(kind, topic, callback, qos, **kwargs)
        reader = readers.pop(topic)
        reader.callback = callback
        return reader

    def activate():
        # The normal installer runs on the gateway executor after its first
        # clock anchor and hub handshake. Keep the DDS samples in their original
        # queues until the original TopicWire callbacks and take trace are live.
        with patch.object(owner.r, 'create_subscription', reuse):
            install_wires()
        if readers or owner.anchor is None or not owner.hub.ready:
            raise RuntimeError('Gateway motion readers cannot be activated')
        gate.armed = True
        owner.record('motion_readers_active')

    owner.install_wires = activate


def install(task):
    from tools.tb_hold.__main__ import update

    dst = task/'rosorin'
    copy2(Path(__file__), dst/'preflight_fix.py')
    site = "if __name__=='__main__':"
    update(dst/'radio_gateway.py', [(site, inspect.getsource(prepare_readers) + '''
connect = transport.connect


def connect_ready(queue):
    connect(queue)
    prepare_readers(queue.owner)


transport.connect = connect_ready
''' + site)])
    site = '        ready = discover(self.session, gateway, control, writers)'
    update(dst/'startup.py', [
        (site, site + '''
        if not self.released and ready:
            self.motion_readers = [topic for robot in ('tb1','tb2','tb3')
                for topic in (f'/{robot}/odom', f'/{robot}/tf')
                if any(e.node_name == 'net01_gateway_r'
                       for e in node.get_subscriptions_info_by_topic(topic))]
            ready = len(self.motion_readers) == 6'''),
        ('        if sample != self.last:', '''        sample['motion_readers'] = getattr(self, 'motion_readers', [])
        if sample != self.last:'''),
    ])
