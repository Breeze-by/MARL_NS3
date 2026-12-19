"""MR3/1. Four independent loopback TCP streams, one ordered D0 admission queue.

Network byte order: magic, version, channel, sender, receiver, session, flow,
global ID, directional sequence, RPC ID, capture monotonic ns, source ROS ns,
payload size, then the unmodified CDR or bound-mask envelope.
"""
from contextlib import ExitStack
import select
import socket
from struct import Struct
import time


MAGIC = b'MR3G'
VERSION = 1
HEADER = Struct('!4sBBBBIHQQQQqI')
MAX_BODY = 4 * 1024 * 1024

# Flows 89/95 preserve the original observer address, on a separate channel.
ROUTES = {89: (0, 1), 95: (0, 1)}
for robot in (1, 2, 3):
    for offset in (1, 2, 3, 4, 5, 14, 201, 203, 205, 206, 207, 208):
        ROUTES[20 * robot + offset] = (robot, 0)
    for offset in (10, 11, 12, 13, 200, 202, 204):
        ROUTES[20 * robot + offset] = (0, robot)


def channel_for(flow):
    return 0 if flow in (89, 95) else max(ROUTES[flow])


def check_route(sender, receiver, flow, rpc, session):
    if ROUTES.get(flow) != (sender, receiver):
        raise ValueError(f'Unauthorized D0 route {sender}->{receiver} flow {flow}')
    valid_rpc = (rpc >> 32 == session and rpc & 0xffffffff) if flow >= 200 else rpc == 0
    if not valid_rpc:
        raise ValueError(f'Invalid D0 RPC identity for flow {flow}')


def decode_header(data, session, channel, uplink, sequence):
    (magic, version, link, sender, receiver, sid, flow, native, seq,
     rpc, captured, source, size) = HEADER.unpack_from(data)
    if (magic, version, sid) != (MAGIC, VERSION, session):
        raise ValueError('Incorrect MR3 header or session')
    check_route(sender, receiver, flow, rpc, sid)
    if link != channel or channel_for(flow) != channel or bool(sender) != uplink:
        raise ValueError('Frame does not belong to this connection or direction')
    if seq != sequence or not 0 < size <= MAX_BODY:
        raise ValueError('Invalid MR3 sequence or length')
    return dict(sender=sender, receiver=receiver, flow=flow, native_id=native, session_id=sid,
                endpoint_capture_monotonic_ns=captured, source_stamp_ns=source, bytes=size+8,
                backend='ROS_LOCAL_WALL_DELAY_FIFO', tcp_channel=link,
                tcp_sequence=seq, tcp_bytes=HEADER.size+size), rpc


class Loopback:
    """Nonblocking duplex TCP. Only a completely received frame can be dispatched."""
    def __init__(self, session):
        self.session = session
        self.sockets = {}
        self.links = []
        self.sent, self.received = {}, {}
        self.offset = 0
        self.buffer = bytearray()
        self.last_id = 0
        with ExitStack() as sockets:
            for channel in range(4):
                with socket.socket() as listener:
                    listener.bind(('127.0.0.1', 0))
                    listener.listen(1)
                    peer = sockets.enter_context(socket.create_connection(listener.getsockname(), timeout=1))
                    central, addr = listener.accept()
                    sockets.enter_context(central)
                    if addr != peer.getsockname():
                        raise ConnectionError('Unexpected loopback peer')
                for sock in (peer, central):
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    sock.setblocking(False)
                self.sockets[channel] = central, peer
                self.links.append(dict(channel=channel, central_port=central.getsockname()[1],
                                       peer_port=peer.getsockname()[1]))
            self._sockets = sockets.pop_all()

    def close(self):
        self._sockets.close()

    def check_connections(self):
        """Detect peer EOF even when a robot has no outgoing data."""
        sockets = [s for pair in self.sockets.values() for s in pair]
        readable, _, _ = select.select(sockets, [], [], 0)
        for sock in readable:
            if not sock.recv(1, socket.MSG_PEEK):
                raise ConnectionError('MR3 peer disconnected')

    def encode(self, frame):
        meta, body, rpc = frame
        sender, receiver, flow = meta['sender'], meta['receiver'], meta['flow']
        check_route(sender, receiver, flow, rpc, self.session)
        if not 0 < len(body) <= MAX_BODY:
            raise ValueError('Invalid MR3 payload length')
        channel = channel_for(flow)
        key = channel, bool(sender)
        sequence = self.sent.get(key, 0) + 1
        header = HEADER.pack(MAGIC, VERSION, channel, sender, receiver, self.session, flow,
                             meta['native_id'], sequence, rpc, meta['endpoint_capture_monotonic_ns'],
                             meta['source_stamp_ns'], len(body))
        self.sent[key] = sequence
        return memoryview(header + body)

    def transfer(self, packet, evidence):
        """One nonblocking step on the FIFO head. Resume short I/O on the next poll."""
        channel, sender = packet[5], packet[6]
        uplink = bool(sender)
        central, peer = self.sockets[channel]
        tx, rx = (peer, central) if uplink else (central, peer)
        if self.offset < len(packet):
            try:
                written = tx.send(packet[self.offset:])
                if not written:
                    raise ConnectionError('MR3 writer disconnected')
                self.offset += written
                if self.offset == len(packet):
                    evidence['tcp_sent_monotonic_ns'] = time.monotonic_ns()
            except BlockingIOError:
                pass
        try:
            data = rx.recv(256 * 1024)
        except BlockingIOError:
            return None
        if not data:
            raise ConnectionError('MR3 peer disconnected')
        self.buffer.extend(data)
        if len(self.buffer) < HEADER.size:
            return None
        key = channel, uplink
        meta, rpc = decode_header(self.buffer, self.session, channel, uplink, self.received.get(key, 0)+1)
        if meta['native_id'] != self.last_id + 1:
            raise ValueError('Missing or repeated MR3 frame')
        if meta['tcp_bytes'] != len(packet):
            raise ValueError('Incorrect MR3 payload length')
        if len(self.buffer) < meta['tcp_bytes']:
            return None
        if len(self.buffer) != meta['tcp_bytes'] or self.offset != len(self.buffer):
            raise ValueError('MR3 stream length mismatch')
        evidence.update(tcp_received_monotonic_ns=time.monotonic_ns(), tcp_channel=channel,
                        tcp_sequence=meta['tcp_sequence'], tcp_bytes=len(self.buffer))
        self.received[key] = meta['tcp_sequence']
        self.last_id = meta['native_id']
        payload = bytes(self.buffer[HEADER.size:])
        self.buffer.clear()
        self.offset = 0
        return meta, payload, rpc
