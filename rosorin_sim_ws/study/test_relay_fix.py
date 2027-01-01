"""Replay tbrd3003's five missing map pairs through both real DDS hops, no robot.

Run inside the Humble namespace from rosorin_sim_ws:
    ./ros.sh python3 -B -m study.test_relay_fix
"""
import csv
import io
import json
import os
from pathlib import Path
import runpy
import shutil
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid

sys.path[:0] = ['/mnt','/mnt/net01']
import shared_navigation_map as shared
import topic_wire
from tools.tb_compact import codec
from tools.tb_compact.gateway import PROFILE
from tools.tb_hold import hold_gateway
from tools.tb_light import uplink
from tools.tb_t98 import ports, map_identity
from tools.tb_wifi import pcap
from study.relay_fix import install


ORDER = Path('/mnt/local-runs/tbrd3003')
PAIRS = ((34132,34151),(35322,35337),(37645,37661),(44602,44625),(50405,50420))


def samples():
    """Recover the unmodified grid CDRs from the AP transmit capture."""
    wifi = ORDER/'z1f1a2/wifi'
    ids = {i for pair in PAIRS for i in pair}
    with (wifi/'txrx.csv').open() as stream:
        rows = {int(r['id']):r for r in csv.DictReader(stream) if int(r['id']) in ids}
    tx = [p for p in pcap.packets(wifi/'tx0.pcap') if p['kind']=='tcp' and p['payload']]
    for pair in PAIRS:
        messages = []
        for i in pair:
            row = rows[i]
            start, size = int(row['tcp_seq']), int(row['bytes'])
            packet = bytearray(size)
            for p in tx:
                if p['dport']!=22000+int(row['channel']):
                    continue
                pos = p['tcp_seq']
                a,b = max(start,pos),min(start+size,pos+len(p['payload']))
                if a<b:
                    packet[a-start:b-start] = p['payload'][a-pos:b-pos]
            messages.append(codec.decode(bytes(packet))[codec.HEADER.size:])
        yield messages


class Burst(unittest.TestCase):
    def node(self, name, domain):
        context = Context()
        context.init(args=[],domain_id=domain)
        self.addCleanup(context.shutdown)
        node = Node(name,context=context,enable_rosout=False)
        self.addCleanup(node.destroy_node)
        return node

    def test_bursts(self):
        bursts = list(samples())
        with TemporaryDirectory() as temp:
            task = Path(temp)
            shutil.copytree(ORDER/'comm',task/'comm')
            (task/'rosorin').mkdir()
            gateway = task/'rosorin/radio_gateway.py'
            shutil.copy2(ORDER/'rosorin/radio_gateway.py',gateway)
            install(task)
            self.replay(bursts,ports,map_identity,1,1,81)
            profile = SimpleNamespace(**runpy.run_path(str(task/'comm/transport_qos.py')))
            with patch.dict(sys.modules,{'tools.tb_t98.transport_qos':profile}):
                fixed = SimpleNamespace(**runpy.run_path(str(task/'comm/ports.py')))
                relay = SimpleNamespace(**runpy.run_path(str(task/'comm/map_identity.py')))
                def exercise():
                    # Increasing only the first hop moves the drop to the second.
                    self.replay(bursts,fixed,map_identity,10,1,83)
                    self.replay(bursts,fixed,relay,10,10,85)
                config = task/'ready.json'
                config.write_text(json.dumps(dict(tb_compact=PROFILE, tb_light=uplink.contract('light'))))
                with patch.dict(os.environ,EXP02_READY=str(config)), patch.object(hold_gateway,'main',exercise):
                    with self.assertRaises(SystemExit) as done:
                        runpy.run_path(str(gateway),run_name='__main__')
                    self.assertIsNone(done.exception.code)

    def replay(self, bursts, adapter, identity, depth, relay_depth, domain):
        src = self.node('source',domain)
        bridge = self.node('bridge',domain)
        dst = self.node('dst',domain+1)
        relay = self.node('relay',domain+1)
        topic = shared.link_topic('tb1')
        spec = topic_wire.flows(shared_navigation=True)[33]
        writer = src.create_publisher(OccupancyGrid,topic,topic_wire.qos(spec))
        self.assertEqual(writer.qos_profile.depth, depth)
        counts, log = {}, io.StringIO()
        typ,qos = adapter.TO_ROBOT['shared_navigation/link_map']
        adapter.bridge(SimpleNamespace(prefix='/tb1/'),bridge,dst,topic,typ,qos,counts)
        with patch.object(shared,'ROBOTS',('tb1',)):
            identity.install_relay(shared,relay,log,'tb1')
        expected = []
        hops = [(bridge,depth),(relay,relay_depth)]
        for node,limit in hops:
            executor = SingleThreadedExecutor(context=node.context)
            self.addCleanup(executor.shutdown)
            executor.add_node(node)
            self.assertEqual(next(s for s in node.subscriptions if s.topic_name==topic).qos_profile.depth,limit)
        self.assertEqual(next(p for p in relay.publishers if p.topic_name==shared.topic('tb1')).qos_profile.depth,1)
        for pair in bursts:
            # Simulate one release batch arriving before the next executor turn.
            for body in pair:
                writer.publish(body)
            for node,limit in hops:
                for _ in range(min(limit,len(pair))):
                    node.executor.spin_once(timeout_sec=.5)
            expected.extend(map_identity.grid_identity(deserialize_message(b,OccupancyGrid)) for b in pair[-relay_depth:])
        received = [json.loads(row)['grid_identity'] for row in log.getvalue().splitlines()]
        print(f'depth={depth}/{relay_depth}: injected={sum(map(len,bursts))} bridge={counts[topic]} relay={len(received)}')
        self.assertEqual(counts[topic],sum(min(depth,len(b)) for b in bursts))
        self.assertEqual(received,expected)


if __name__=='__main__':
    unittest.main()
