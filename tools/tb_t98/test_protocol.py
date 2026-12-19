"""MR3/1 stream, session and route checks without ROS or a simulation."""
import socket
import time
import unittest

from .protocol import HEADER, MAX_BODY, ROUTES, Loopback, decode_header


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.link = Loopback(7)
        self.addCleanup(self.link.close)

    def packet(self, flow=21, native=1, body=b'CDR'):
        sender, receiver = ROUTES[flow]
        meta = dict(flow=flow, sender=sender, receiver=receiver, native_id=native,
                    endpoint_capture_monotonic_ns=1234, source_stamp_ns=5678)
        return self.link.encode((meta, body, (7 << 32) + 5 if flow >= 200 else 0))

    def test_partial_io_and_per_direction_sequence(self):
        # More than a receive buffer and a forced short write, then the
        # reverse direction, another robot and the observer-only stream.
        self.link.sockets[1][1].setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
        for native, (flow, channel, seq) in enumerate(((21, 1, 1), (220, 1, 1), (22, 1, 2),
                                                      (41, 2, 1), (89, 0, 1)), 1):
            body = bytes(range(256)) * 4096 if native == 1 else b'payload'
            packet = self.packet(flow, native, body)
            evidence = {}
            if native == 1:
                self.assertIsNone(self.link.transfer(packet, evidence))
            deadline = time.monotonic()+2
            result = None
            while result is None:
                self.assertLess(time.monotonic(), deadline)
                result = self.link.transfer(packet, evidence)
            meta, payload, rpc = result
            self.assertEqual(payload, body)
            self.assertEqual(rpc, (7 << 32) + 5 if flow == 220 else 0)
            self.assertEqual((meta['flow'], meta['tcp_channel'], meta['tcp_sequence']), (flow, channel, seq))
            self.assertEqual((meta['native_id'], meta['source_stamp_ns']), (native, 5678))
            self.assertEqual(evidence['tcp_bytes'], HEADER.size + len(body))

    def test_invalid_headers_and_foreign_routes(self):
        packet = self.packet()
        for channel, up in ((0, True), (2, True), (3, True), (1, False)):
            with self.assertRaises(ValueError):
                decode_header(packet, 7, channel, up, 1)
        for index, invalid in [(0, b'xxxx'), (1, 0), (2, 2), (3, 2), (4, 3),
                               (5, 8), (6, 26), (8, 0), (9, 1), (-1, 0), (-1, MAX_BODY+1)]:
            values = list(HEADER.unpack_from(packet))
            values[index] = invalid
            with self.subTest(index=index), self.assertRaises(ValueError):
                decode_header(HEADER.pack(*values), 7, 1, True, 1)

    def test_replay_and_disconnect(self):
        packet = self.packet()
        self.assertIsNotNone(self.link.transfer(packet, {}))
        with self.assertRaisesRegex(ValueError, 'sequence'):
            self.link.transfer(packet, {})
        self.link.sockets[3][0].shutdown(socket.SHUT_RDWR)
        with self.assertRaises(ConnectionError):
            self.link.check_connections()
