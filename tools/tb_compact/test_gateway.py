"""Offline tests only. Feed actual MR3/1 packets into the receipt boundary."""
from collections import deque
import unittest
from unittest.mock import patch

from tools.tb_t98 import gateway_audit as gateway
from tools.tb_t98.protocol import HEADER,ROUTES
from .gateway import CompactRadio
from . import audit,codec


def submit(flow,body):
    link = CompactRadio.__new__(CompactRadio)
    link.session,link.latest,link.target = 7,audit.START,audit.START+10_000_000
    link.anchors,link.queue = {audit.START:1},deque()
    link.sent,link.received,link.arrivals = {},{},{}
    sender,receiver = ROUTES[flow]
    meta = dict(sender=sender,receiver=receiver,flow=flow,native_id=1,endpoint_capture_monotonic_ns=10,
                source_stamp_ns=audit.START)
    frame = dict(flow=flow,sequence=1,sender=sender,receiver=receiver,rpc_id=0,bytes=len(body),
                 capture_monotonic_ns=11,due_monotonic_ns=11,capture_sim_ns=audit.START,
                 wifi_admit_ns=audit.START,wifi_submit_monotonic_ns=12)
    link.submit(link.encode((meta,body,0)),frame)
    wire,row = link.queue.popleft()
    link.in_flight = {1:row}
    return link,bytes(wire),row


class CompactTest(unittest.TestCase):
    def test_receipts(self):
        for flow in (*sorted(codec.FLOWS),23,89):
            for body in (bytes(4096),bytes(range(12))):
                link,wire,row = submit(flow,body)
                link.complete(wire,link.target)
                meta,received,_ = link.arrivals[1]
                self.assertEqual((received,meta['bytes'],meta['tcp_bytes']),(body,len(body)+8,len(wire)))
                result = audit.verify_frames([row],link.target)
                self.assertEqual(result['wire_mr3_bytes'],len(wire) if flow!=89 else 0)
                self.assertEqual(result['compressed_frames'],int(flow in codec.FLOWS and len(body)==4096))

    def test_no_fallback(self):
        link,wire,row = submit(30,bytes(4096))
        row['logical_tx_mr3_sha256'] = 'different'
        with self.assertRaisesRegex(ValueError,'decode mismatch'):
            link.complete(wire,link.target)
        self.assertFalse(link.arrivals)

    def test_wifi_fifo(self):
        link,wire,row = submit(21,bytes(4096))
        link.complete(wire,link.target)
        meta,received,rpc = link.arrivals[1]
        now = row['wifi_return_monotonic_ns']
        row.update(release_monotonic_ns=now+1,release_sim_ns=link.target)
        meta['endpoint_receive_monotonic_ns'] = now+2
        event = dict(kind='destination_complete_message',meta=meta,rpc_id=rpc,
                     cdr_bytes=len(received),monotonic_ns=now+3)
        state = dict(mode='A',failure=None,hub_deliveries=[],records=[event])
        queue = dict(schema='ros-local-wall-delay-fifo-v1',delay_ns=0,
                     close=dict(admitted_frames_pending=0),frames=[row])
        with patch.dict(vars(gateway)):
            audit.install('good',7)
            self.assertEqual(gateway.check_fifo(state,queue,7)[1][21],4096)
            row['logical_mr3_bytes'] -= HEADER.size
            with self.assertRaises(ValueError):
                gateway.check_fifo(state,queue,7)
