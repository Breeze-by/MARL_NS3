"""Real loopback sockets and synthetic FIFO evidence only. No robot or Gazebo."""
import json
from pathlib import Path
import select
import sys
from tempfile import TemporaryDirectory
from time import monotonic_ns
import unittest
from unittest.mock import patch

from tools.tb_t98.protocol import ROUTES, channel_for
from . import wire


def frame(flow, seq=1, payload=b'CDR'):
    src,dst = ROUTES[flow]
    meta = dict(flow=flow,native_id=seq,sender=src,receiver=dst,
                endpoint_capture_monotonic_ns=1,source_stamp_ns=0)
    return meta,payload,(7<<32)+seq if flow>=200 else 0


class WireTests(unittest.TestCase):
    def test_all_doses_on_real_bidirectional_tcp_and_supervisor(self):
        for ms,flow in zip(wire.DELAYS,(21,220,89,95,34,223),strict=True):
            with self.subTest(ms=ms,flow=flow):
                link = wire.DelayedLoopback(7,ms=ms)
                self.addCleanup(link.close)
                msg = frame(flow)
                packet = link.encode(msg)
                rx = link.sockets[channel_for(flow)][int(not msg[0]['sender'])]
                row = dict(capture_monotonic_ns=monotonic_ns())
                deadline = row['capture_monotonic_ns']+ms*1_000_000
                if ms:
                    self.assertIsNone(link.transfer(packet,row))
                    self.assertEqual(link.offset,0)
                    self.assertIsNone(row['mr3_first_attempt_ns'])
                    self.assertFalse(select.select([rx],[],[],max(0,deadline-monotonic_ns())/1e9)[0])
                result = link.transfer(packet,row)
                if result is None:
                    self.assertTrue(select.select([rx],[],[],1)[0])
                    result = link.transfer(packet,row)
                self.assertEqual(result[1:],msg[1:])
                self.assertEqual(row['mr3_due_monotonic_ns'],deadline)
                self.assertLessEqual(deadline,row['mr3_first_attempt_ns'])
                self.assertLessEqual(row['mr3_first_attempt_ns'],row['tcp_sent_monotonic_ns'])

    def test_short_io_preserves_first_attempt(self):
        link = wire.DelayedLoopback(7,ms=100)
        self.addCleanup(link.close)
        msg = frame(21,payload=b'a'*500_000)
        packet = link.encode(msg)
        row = dict(capture_monotonic_ns=monotonic_ns()-100_000_000)
        self.assertIsNone(link.transfer(packet,row))
        first = row['mr3_first_attempt_ns']
        deadline = monotonic_ns()+1_000_000_000
        result = None
        while result is None:
            self.assertLess(monotonic_ns(),deadline)
            result = link.transfer(packet,row)
        self.assertEqual(first,row['mr3_first_attempt_ns'])
        self.assertEqual(result[1],msg[1])

    def test_runner_checks_order_and_preserves_gateway_arguments(self):
        from tools.tb_t98 import runtime
        def init(monitor,ready):
            monitor.transport_args = ['--transport',wire.TRANSPORT]
        ready = dict(mr3_delay=dict(base='D0',one_way_wall_ms=300,supervision_flows=[89,95]),
                     tb_t98=dict(transport=wire.TRANSPORT))
        with patch.object(runtime.Monitor,'__init__',init), patch.object(runtime,'WRAPPER','unused'):
            wire.install(300)
            monitor = runtime.Monitor(ready)
            self.assertEqual(runtime.WRAPPER,str(Path(wire.__file__).resolve()))
            argv = [runtime.WRAPPER,'42',*monitor.transport_args,'--session-id','7']
            ready['mr3_delay']['one_way_wall_ms'] = 200
            with self.assertRaises(ValueError):
                runtime.Monitor(ready)

        def production():
            self.assertEqual(sys.argv[1:],['42','--transport',wire.TRANSPORT,'--session-id','7'])
            link = wire.gateway.Loopback(7)
            self.addCleanup(link.close)
            self.assertEqual(link.delay_ns,300_000_000)
            return 29
        with patch.object(sys,'argv',argv),patch.object(wire.gateway,'main',production):
            self.assertEqual(wire.main(),29)
        self.assertIs(wire.gateway.Loopback,wire.Loopback)
        for invalid in (-100,True,100.,1,600):
            with self.assertRaises(ValueError):
                wire.install(invalid)

    def test_population_and_timing_tampering(self):
        with TemporaryDirectory() as directory:
            case = Path(directory)/'case'
            case.mkdir()
            (case.parent/'audit').mkdir()
            flows = (21,33,34,89,95,220,221,222,223)
            report = dict(case='case',session=7,gateway=dict(
                transport=wire.TRANSPORT,frames_by_flow=dict.fromkeys(flows,1)))
            (case.parent/'audit/case.json').write_text(json.dumps(report))
            rows = []
            for n,flow in enumerate(flows,1):
                meta,_,rpc = frame(flow,n)
                capture = n*1_000_000
                due = capture+400_000_000
                rows.append(dict(sequence=n,sender=meta['sender'],receiver=meta['receiver'],
                    flow=flow,rpc_id=rpc,capture_monotonic_ns=capture,due_monotonic_ns=capture,
                    mr3_delay_ns=400_000_000,mr3_due_monotonic_ns=due,mr3_first_attempt_ns=due,
                    tcp_sent_monotonic_ns=due+1,tcp_received_monotonic_ns=due+2,
                    release_monotonic_ns=due+3,injected_hold_ns=400_000_003,
                    capture_sim_ns=0,release_sim_ns=100_000_000))
            queue = dict(schema='ros-local-wall-delay-fifo-v1',clock='time.monotonic_ns',
                         delay_ns=0,close=dict(admitted_frames_pending=0),frames=rows)
            def check():
                (case/'ros-delay-queue.json').write_text(json.dumps(queue))
                return wire.verify(case,400)
            result = check()
            self.assertEqual(result['frames'],len(flows))
            groups = result['groups']
            for name,count in dict(uplink=4,downlink=3,supervision=2,goals=1,results=1,
                                   maps=1,shared_maps=1,plans=1).items():
                self.assertEqual(groups[name]['n'],count)
                self.assertEqual(groups[name]['wall_ms']['min'],400.000003)
                self.assertEqual(groups[name]['sim_ms']['p95'],100.)
            first = rows[0]
            for bad in [dict(sequence=9),dict(mr3_delay_ns=0),dict(mr3_due_monotonic_ns=42),
                        dict(mr3_first_attempt_ns=first['mr3_due_monotonic_ns']-1),
                        dict(tcp_sent_monotonic_ns=0),dict(release_sim_ns=-1)]:
                with self.subTest(bad=bad),patch.dict(first,bad),self.assertRaises(ValueError):
                    check()
            rows.pop()
            with self.assertRaisesRegex(ValueError,'population'):
                check()
