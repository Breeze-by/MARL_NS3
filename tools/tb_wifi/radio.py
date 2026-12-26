"""Duplex MR3 transport. Only bytes returned by ns-3 enter the delivery FIFO."""
from collections import deque
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import socket
from struct import Struct
import subprocess
import time
import zlib

from tools.tb_t98.protocol import HEADER, Loopback, MAX_BODY, decode_header
from tools.tb_stable.native import mapping


ROOT = Path(__file__).resolve().parents[2]
EXE = ROOT/'local-runs/tbwdev22/native/wifi-link'
ONLINE_EXE = ROOT/'local-runs/tbwf23/native/wifi-link'
BACKEND = 'MR3_NS3_TCP_WIFI'
PAIR = Struct('!QI')
POSITIONS = Struct('!9d')
TICK = 10_000_000
TAIL = 1 << 63
LINKS = [dict(channel=i,path='wifi' if i else 'ap_loopback',
              central_port=21000+i,peer_port=22000+i) for i in range(4)]
MODES = ('good','poor','weak')
ONLINE_VARIANTS = {
    **{f'attenuation:{db}':dict(loss_db=db) for db in (17,17.5,18,18.5,19,20,21,22,23,24)},
    **{f'load:{mbps}':dict(load_mbps=mbps) for mbps in (180,240)},
}
ONLINE_MODES = (*MODES,*ONLINE_VARIANTS)


def artifacts(exe=EXE):
    """Default to the sealed two-second build for historical tb_sync replay."""
    libraries = sorted((exe.parent/'lib').glob('libns3.40-*.so'))
    if len(libraries)!=13:
        raise ValueError('Expected the sealed ns-3.40 installation with 13 DSOs')
    return [exe,*libraries]


def online_artifacts():
    return artifacts(ONLINE_EXE)


def profile(mode, seed, session):
    if mode not in MODES:
        raise ValueError('Expected a registered Wi-Fi profile')
    return dict(mode=mode,seed=seed,session=session,backend=BACKEND,clock='R92 simulation',
                links=LINKS,supervision=[89,95],manual_delay_s=0,manual_loss=0,
                mcs=7,power_dbm=16,load_mbps=120 if mode=='poor' else 0,
                loss_db=16 if mode=='weak' else 0,offset_ns=2_000_000_000)


def online_profile(mode, seed, session):
    if mode in ONLINE_VARIANTS:
        config = dict(profile('good',seed,session),mode=mode,**ONLINE_VARIANTS[mode])
    else:
        config = profile(mode,seed,session)
    return dict(config,admission='r92-interval-v1',release='channel-fifo-v1',
                offset_ns=3_000_000_000)


def project(g0,g1,mono0,mono1,captured):
    """Map a capture into [g0, g1) using the two observed R92 updates."""
    if g1<=g0 or mono1<=mono0 or not mono0<=captured<=mono1:
        raise ValueError('Invalid R92 capture interval')
    # With equal monotonic timestamps, the ROS capture clock chooses the side.
    return g0+min(g1-g0-1,(captured-mono0)*(g1-g0)//(mono1-mono0))


class Radio:
    # Reuse MR3/1 serialization only. No host TCP connection or copying
    # from the sending bytes to the destination exists in this transport.
    encode = Loopback.encode
    links = LINKS

    def __init__(self,session,directory,config,starts):
        if session!=config['session']:
            raise ValueError('MR3 and Wi-Fi sessions differ')
        self.session = session
        self.sent, self.received = {}, {}
        self.positions = [(x,y,.15) for x,y,_ in starts]
        self.model_updates = 0
        self.queue = deque()
        self.in_flight = {}
        self.arrivals = {}
        self.target = 0
        self.latest = None
        self.anchors = {}
        self.right = {}
        self.clock_handle = None
        self.output = memoryview(b'')
        self.input = bytearray()
        self.waiting = False
        self.remaining = None
        out = Path(directory)/'wifi'
        out.mkdir()
        self.directory = out
        self.mobility = (out/'mobility.csv').open('x')
        self.writer = csv.writer(self.mobility)
        self.writer.writerow(['step_ns','drain','model_updates','frames',
                              *(f'tb{i}_{k}' for i in (1,2,3) for k in 'xyz')])
        self.sock,child = socket.socketpair()
        try:
            with child, (out/'worker.log').open('xb') as stderr:
                self.child = subprocess.Popen([ONLINE_EXE,config['mode'],str(config['seed']),str(session),out],
                    stdin=child,stdout=child,stderr=stderr)
            self.sock.settimeout(10)
            hello = self.sock.makefile('rb',buffering=PAIR.size)
            with hello:
                if hello.read(PAIR.size)!=PAIR.pack(0,0):
                    raise ConnectionError('Wi-Fi worker did not confirm its four TCP connections')
            proc = Path('/proc')/str(self.child.pid)
            maps = (proc/'maps').read_text().splitlines()
            entry = dict(pid=self.child.pid,parent_pid=os.getpid(),config=config,
                         argv=(proc/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0'),
                         loaded=[mapping(maps,p) for p in online_artifacts()])
            with (out/'worker.json').open('x') as log:
                json.dump(entry,log,indent=2)
            self.sock.setblocking(False)
        except BaseException:
            self.sock.close()
            self.mobility.close()
            if hasattr(self,'child'):
                self.child.wait(timeout=5)
            raise

    def check_connections(self):
        if self.child.poll() is not None:
            raise ConnectionError(f'Wi-Fi worker exited early: {self.child.returncode}')

    def anchor(self,sim_ns,monotonic_ns):
        if self.latest is not None:
            if sim_ns==self.latest:
                return
            if sim_ns<self.latest or monotonic_ns<=self.anchors[self.latest]:
                raise ValueError('R92 anchors must advance on both clocks')
            self.right[self.latest] = sim_ns
        self.anchors[sim_ns] = monotonic_ns
        self.latest = sim_ns

    def submit(self,packet,row):
        if row['capture_sim_ns']!=self.latest or row['capture_monotonic_ns']<self.anchors[self.latest]:
            raise ValueError('MR3 capture does not match the latest R92 anchor')
        row['tx_mr3_sha256'] = sha256(packet).hexdigest()
        self.queue.append((packet,row))

    def step(self,sim,drain):
        if sim!=self.latest:
            raise ValueError('R92 clock and Wi-Fi anchors disagree')
        # An idle gap can precede startup. Advance in bounded steps and
        # never submit an observation to an earlier clock interval.
        target = min(sim,self.target+1_000_000_000)
        if drain and target<=self.target:
            target = self.target+TICK
        if target<=self.target:
            return
        xyz = [v for p in self.positions for v in p]
        parts = [None,POSITIONS.pack(*xyz)]
        while self.queue:
            packet,row = self.queue[0]
            g0 = row['capture_sim_ns']
            g1 = self.right.get(g0)
            if drain and (g1 is None or self.target>g0):
                # Frozen R92 or new Action RPC during the explicit final drain.
                capture = max(g0,self.target)
                kind = 'drain'
            else:
                # Leave the current interval open until its actual right anchor.
                if g0>=target or g1 is None:
                    break
                capture = project(g0,g1,self.anchors[g0],self.anchors[g1],row['capture_monotonic_ns'])
                kind = 'interval'
            if capture>target:
                break
            if capture<self.target:
                raise ValueError('MR3 capture behind the active ns-3 timeline')
            self.queue.popleft()
            row.update(wifi_admit_ns=capture,wifi_admit_kind=kind,wifi_submit_step_ns=target,
                       wifi_submit_drain=drain,wifi_submit_monotonic_ns=time.monotonic_ns())
            self.in_flight[row['sequence']] = row
            parts.extend((PAIR.pack(capture,len(packet)),packet))
        count = (len(parts)-2)//2
        parts[0] = PAIR.pack(target | (TAIL if drain else 0),count)
        self.writer.writerow([target,int(drain),self.model_updates,count,*xyz])
        self.target = target
        self.output = memoryview(b''.join(parts))
        self.waiting = True

    def complete(self,packet,rx_ns):
        channel,sender = packet[5],packet[6]
        key = channel,sender
        meta,rpc = decode_header(packet,self.session,channel,bool(sender),self.received.get(key,0)+1)
        seq = meta['native_id']
        row = self.in_flight.pop(seq,None)
        fingerprint = sha256(packet).hexdigest()
        if (not row or fingerprint!=row['tx_mr3_sha256'] or meta['tcp_bytes']!=len(packet)
                or not row['wifi_admit_ns']<=rx_ns<=self.target):
            raise ValueError(f'Bad or duplicate ns-3 completion {seq}')
        self.received[key] = meta['tcp_sequence']
        meta.update(backend=BACKEND,wifi_rx_ns=rx_ns)
        body = packet[HEADER.size:]
        row.update(wifi_rx_ns=rx_ns,wifi_step_ns=self.target,wifi_return_monotonic_ns=time.monotonic_ns(),
                   rx_mr3_sha256=fingerprint,rx_cdr_sha256=sha256(body).hexdigest(),
                   mr3_crc32=zlib.crc32(packet),tcp_channel=channel,tcp_sequence=meta['tcp_sequence'],
                   tcp_bytes=len(packet))
        self.arrivals[seq] = meta,body,rpc

    def pump(self,sim,drain):
        if not self.waiting:
            self.step(sim,drain)
            if not self.waiting:
                return
        try:
            while self.output:
                sent = self.sock.send(self.output)
                if not sent:
                    raise ConnectionError('Wi-Fi worker disconnected')
                self.output = self.output[sent:]
            while self.waiting:
                data = self.sock.recv(256*1024)
                if not data:
                    raise ConnectionError('Wi-Fi worker EOF')
                self.input.extend(data)
                if self.remaining is None:
                    if len(self.input)<PAIR.size:
                        continue
                    target,self.remaining = PAIR.unpack_from(self.input)
                    if target!=self.target or self.remaining>len(self.in_flight):
                        raise ValueError('Unexpected ns-3 batch response')
                    del self.input[:PAIR.size]
                while self.remaining and len(self.input)>=PAIR.size:
                    stamp,size = PAIR.unpack_from(self.input)
                    if not HEADER.size<size<=HEADER.size+MAX_BODY:
                        raise ValueError('Invalid MR3 response size')
                    if len(self.input)<PAIR.size+size:
                        break
                    self.complete(bytes(self.input[PAIR.size:PAIR.size+size]),stamp)
                    del self.input[:PAIR.size+size]
                    self.remaining -= 1
                if self.remaining==0:
                    if self.input:
                        raise ValueError('Trailing bytes after ns-3 batch response')
                    self.remaining = None
                    self.waiting = False
        except BlockingIOError:
            return

    def close(self):
        clean = not (self.queue or self.waiting or self.in_flight or self.arrivals)
        try:
            if self.clock_handle is not None:
                self.clock_handle.unregister()
                self.clock_handle = None
            if clean:
                self.sock.settimeout(2)
                self.sock.sendall(PAIR.pack(self.target,0xffffffff))
        finally:
            self.sock.close()
            self.mobility.close()
            try:
                self.child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
                raise
        self.clean = bool(clean and self.child.returncode==0)
        with (self.directory/'anchors.csv').open('x') as log:
            writer = csv.writer(log)
            writer.writerow(['sim_ns','monotonic_ns'])
            writer.writerows(self.anchors.items())
        with (self.directory/'exit.json').open('x') as log:
            json.dump(dict(pid=self.child.pid,returncode=self.child.returncode,clean=self.clean,
                           last_step_ns=self.target,unsent=len(self.queue),in_flight=len(self.in_flight),
                           buffered=len(self.arrivals),waiting=self.waiting),log)
