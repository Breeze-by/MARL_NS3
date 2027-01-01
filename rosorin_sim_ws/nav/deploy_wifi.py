"""MR3/1 on actual ns-3.40 TCP for ROSORIN-only deployment trials."""
import json
import sys
from time import monotonic_ns
from pathlib import Path
import select
import zlib

sys.path.insert(0,'/mnt')
from tools.tb_wifi import radio


class Link:
    def __init__(self, out, mode, starts, session, wmm=False, seed=22345, *, burst=None, journal='deliveries.jsonl', prompt=False, buffered=False):
        self.prompt=prompt
        config = radio.online_profile('good', seed, session)
        if mode=='explore' and wmm:
            radio.ONLINE_EXE=radio.ROOT/'local-runs/rosodrop02/native/wifi-link'
            config.update(fixed_wmm=True)
        if mode in ('burst','isolate'):
            worker = ('rosodrop02' if wmm else 'rosodrop01') if mode=='isolate' else 'tbhold24dev'
            radio.ONLINE_EXE = radio.ROOT/'local-runs'/worker/'native/wifi-link'
            config.update(mode='burst',burst_start_ns=25500000000,burst_end_ns=26300000000,
                          burst_loss_db=160,affected=[2] if mode=='isolate' else [1,2,3],
                          fixed_wmm=wmm)
        if buffered:
            radio.ONLINE_EXE=Path(__file__).resolve().parents[1]/'study/deploy05/radio-buffered/worker'
            config['buffered_evidence']=True
        if burst:
            radio.ONLINE_EXE=Path(__file__).resolve().parents[1]/'study/deploy05'/('radio-compact/worker' if burst=='compact' else 'radio/worker')
            if burst=='compact':
                config.update(packet_debug=False)
                burst='isolate'
            config.update(mode=burst,burst_start_ns=25_500_000_000,
                          burst_end_ns=25_620_000_000 if burst=='brief' else 26_300_000_000,
                          burst_loss_db=160,affected=[1,2,3] if burst=='blackout' else [2])
        self.wifi = radio.Radio(session,out,config,starts)
        self.seq = 0
        self.journal = (out/journal).open('x')

    def send(self, i, up, msg, *, source=None):
        t = self.wifi.latest
        self.seq += 1
        mark = monotonic_ns()
        meta = dict(sender=i if up else 0,receiver=0 if up else i,flow=20*i+(1 if up else 10),
                    native_id=self.seq, endpoint_capture_monotonic_ns=mark, source_stamp_ns=t if source is None else source)
        body = zlib.compress(json.dumps(msg,allow_nan=False,separators=(',',':')).encode(),1)
        self.wifi.submit(self.wifi.encode((meta,body,0)), dict(sequence=self.seq,capture_sim_ns=t,
                                                               capture_monotonic_ns=mark))

    def step(self, ns, drain=False):
        w = self.wifi
        w.anchor(ns,monotonic_ns())
        w.pump(ns,drain)
        # Keep the radio receive path independent of the next /clock callback.
        # No synthetic ack or time advance. Stop waiting after 2 wall ms.
        if self.prompt and w.waiting and not drain:
            rd,wr,_=select.select([w.sock],[w.sock] if w.output else [],[],.002)
            if rd or wr:
                w.pump(ns,False)
        for meta,body,_ in w.arrivals.values():
            msg = json.loads(zlib.decompress(body))
            src, dst, sent = meta['sender'], meta['receiver'], meta['source_stamp_ns']
            kind=('drain_' if drain else '')+msg['type']
            self.journal.write(json.dumps([meta['native_id'],sent,meta['wifi_rx_ns'],ns,
                                           src,dst,kind,msg.get('seq')])+'\n')
            self.rx_id=meta['native_id']
            yield src,dst,sent,msg
        w.arrivals.clear()

    def close(self):
        w = self.wifi
        for _ in range(5000):
            if not (w.waiting or w.queue or w.in_flight or w.arrivals):
                break
            list(self.step(w.latest,True))
            if w.waiting:
                select.select([w.sock],[],[],.002)
        self.journal.close()
        w.close()
        if not w.clean:
            raise RuntimeError('Incomplete ns-3 shutdown')
