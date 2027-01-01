"""Pace Gazebo by completed ns-3 batches, never by successful packet arrival.

install(out) after campaign.setup, before launching Gazebo. In the SIL radio
supervisor construct Fence(out), iterate fence.step(link, t) in place of
link.step(t), fence.commit(link,t) after all handoffs and ingress submissions.
Call fence.close() first in finally, before endpoint shutdown and link.close().
"""
import csv
import os
from pathlib import Path
import select
from struct import Struct
import time
from xml.etree import ElementTree as ET

TICK = 10_000_000
ACK = Struct('=q')
PLUGIN = Path(__file__).parent/'build/librosorin_radio_fence.so'


def install(out):
    out = Path(out).resolve()
    tree = ET.parse(out/'scene.world')
    world = tree.find('world')
    if world.findtext('physics/max_step_size') != '0.001' or not PLUGIN.is_file():
        raise ValueError('Build the radio fence for the 1 ms deployment world first')
    plugin = ET.SubElement(world, 'plugin', name='radio_fence',
                           filename='/media/study/deploy06/sync/build/'+PLUGIN.name)
    ET.SubElement(plugin, 'directory').text = str(out)
    os.mkfifo(out/'sync.pipe', 0o600)
    tree.write(out/'scene.world', encoding='unicode')


class Fence:
    def __init__(self, out):
        self.out = Path(out)
        self.pipe = self.out/'sync.pipe'
        self.failure = self.out/'sync-failed.txt'
        self.fd = None
        self.last = 0
        self.pending = None
        self.log = (self.out/'sync-radio.csv').open('x')
        self.rows = csv.writer(self.log, lineterminator='\n')
        self.rows.writerow(('clock_ns','previous_ns','started_host_ns','completed_host_ns',
                            'committed_host_ns','frames','in_flight','queued'))

    def check(self):
        if self.failure.exists():
            raise TimeoutError(self.failure.read_text().strip())

    def step(self, link, t):
        self.check()
        w = link.wifi
        if t <= self.last or t%TICK or w.waiting or w.target!=self.last or self.pending:
            raise ValueError(f'Unexpected radio state at {t}, last={self.last}, target={w.target}')
        started = time.monotonic_ns()
        count = 0
        while True:
            # Link.step anchors once at the actual current /clock reading.
            # Same-tick retries only service socket I/O, not a historical tick.
            for message in link.step(t):
                count += 1
                yield message
            if not w.waiting and w.target == t:
                break
            remaining = 2.0-(time.monotonic_ns()-started)/1e9
            if remaining<=0:
                self.failure.write_text(f'ns-3 response timeout at {t}, target {w.target}\n')
                raise TimeoutError(self.failure.read_text().strip())
            if w.waiting:
                select.select([w.sock],[w.sock] if w.output else [],[],remaining)
        self.pending = (t,self.last,started,time.monotonic_ns(),count)

    def commit(self, link, t):
        self.check()
        w = link.wifi
        if not self.pending or self.pending[0]!=t or w.target!=t or w.waiting or w.arrivals:
            raise RuntimeError('Cannot acknowledge an incomplete radio exchange')
        if self.fd is None:
            self.fd = os.open(self.pipe, os.O_WRONLY | os.O_NONBLOCK)
        os.write(self.fd, ACK.pack(t))
        clock,prev,start,done,frames = self.pending
        self.rows.writerow((clock,prev,start,done,time.monotonic_ns(),frames,len(w.in_flight),len(w.queue)))
        self.last, self.pending = t, None
        if t%1_000_000_000==0:
            self.log.flush()

    def close(self):
        self.log.close()
        if self.fd is not None:
            try:
                os.write(self.fd, ACK.pack(0))  # no further clock limit during supervised stop
            except BrokenPipeError:
                self.failure.write_text('Physics process lost before final radio release\n')
            finally:
                os.close(self.fd)
        self.pipe.unlink(missing_ok=True)
