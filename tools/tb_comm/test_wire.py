"""Protocol and observed-clock tests. No live ROS graph or simulator."""
from pathlib import Path
import json
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from tools.tb_t98.protocol import Loopback, ROUTES
from . import wire


class Queue:
    """Minimal SocketFIFO mechanism with a real loopback TCP pair."""
    def __init__(self):
        self.tcp = Loopback(7)
        self.rows = []

    def admit(self, frame, wall_ns, sim_ns):
        self.packet = self.tcp.encode(frame)
        self.rows.append(dict(capture_sim_ns=sim_ns,sequence=len(self.rows)+1,flow=frame[0]['flow'],
                              sender=frame[0]['sender'],bytes=len(frame[1])))

    def release_due(self, wall_ns, sim_ns, phase):
        row = self.rows[-1]
        msg = self.tcp.transfer(self.packet,row)
        if msg:
            row['release_sim_ns'] = sim_ns
        return msg


def message(flow, seq):
    sender, receiver = ROUTES[flow]
    meta = dict(flow=flow,sender=sender,receiver=receiver,native_id=seq,
                endpoint_capture_monotonic_ns=1,source_stamp_ns=0)
    return meta,b'CDR',((7<<32)+seq if flow>=200 else 0)


class TestWire(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.queue = Queue()
        self.addCleanup(self.queue.tcp.close)

    def test_sim_deadline_and_boundary(self):
        config = wire.profile('d5',7)
        q = self.queue
        wire.SimulationHold(q,config,self.directory)
        start = wire.START_NS
        end = start+wire.NS
        for i,(flow,stamp,delay) in enumerate([
                (89,start-wire.TICK,0),(220,start,50),(95,end-wire.TICK,50),
                (21,end,50),(34,end+wire.NS//2,25),(221,end+wire.NS,0)],1):
            frame = message(flow,i)
            q.admit(frame,1,stamp)
            if i==3:
                (self.directory/'t98-stop-request.json').write_text(json.dumps(dict(bound_ns=end)))
            due = stamp+delay*wire.TICK
            if delay:
                self.assertIsNone(q.release_due(1000*wire.NS,due-wire.TICK,'open_ingress'))
                self.assertNotIn('tcp_sent_monotonic_ns',q.rows[-1])
            self.assertEqual(q.release_due(1000*wire.NS,due,'open_ingress')[1:],frame[1:])
        report = wire.timing(q.rows,config,end)
        self.assertEqual((report['in_window'],report['cross_end']),(1,1))
        self.assertEqual(report['delay_s']['mean'],.5)
        q.rows[1]['comm_first_attempt_sim_ns'] -= 1
        with self.assertRaises(ValueError):
            wire.timing(q.rows,config,end)

    def test_delay_profiles(self):
        for i, arm in enumerate(wire.ARMS[:6]):
            self.assertEqual(wire.delay_ticks(wire.profile(arm,123),wire.START_NS),10*i)
        for arm,amplitude in [('j1',10),('j2',20)]:
            config = wire.profile(arm,123)
            ticks = [wire.delay_ticks(config,t*wire.TICK) for t in range(320)]
            self.assertEqual((min(ticks),sum(ticks)/320,max(ticks)),(30-amplitude,30,30+amplitude))
            self.assertTrue(all(abs(a-b)<=1 for a,b in zip(ticks,ticks[1:]+ticks[:1])))

    def test_drop_only_after_tcp_and_before_publish(self):
        q = self.queue
        delivered = []
        captured = []
        class Base:
            def __init__(self, directory):
                self.directory, self.delay_queue = directory,q

            def record(self,*args,**kwargs):
                pass

            def install_wires(self):
                self.wires = {'C':SimpleNamespace(receive=lambda meta,*_:delivered.append(meta))}
        config = wire.profile('l2',123)
        owner = wire.study_gateway(Base,config)(self.directory)
        owner.install_wires()
        for i,flow in enumerate([21,34,22]*30,1):
            captured.append(dict(direct_native_id=i,source_topic='/tb1/'+{21:'map',34:'plan',22:'odom'}[flow],
                                 endpoint_capture_monotonic_ns=1,flow=flow,bytes=3,
                                 cdr_sha256=wire.hashlib.sha256(b'CDR').hexdigest()))
            q.admit(message(flow,i),1,wire.START_NS)
            f = q.release_due(1,wire.START_NS+30*wire.TICK,'open_ingress')
            owner.wires['C'].receive(*f)
        log = dict(topics=dict(R=dict(captured=captured),C=dict(delivered=delivered)))
        data = dict(frames=q.rows,close=dict(begin_monotonic_ns=2))
        _, subset = wire.surviving_topics(log,data,config)
        self.assertEqual([d['native_id'] for d in delivered],[d['sequence'] for d in subset['frames']])
        self.assertEqual(sum(d['flow']==22 for d in delivered),30)
        self.assertLess(len(delivered),90)
        self.assertEqual(q.tcp.last_id,90)
        bad = next(r for r in q.rows if 'comm_drop_cdr_sha256' in r)
        bad.pop('comm_drop_cdr_sha256')
        with self.assertRaises(ValueError):
            wire.surviving_topics(log,data,config)
