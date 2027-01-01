"""Offline fixed-snapshot and cancellation lifecycle tests, no simulation."""
from concurrent.futures import Future
from types import SimpleNamespace
import gzip
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from nav import mission_finish_test
from nav.finish_refresh import Explorer, NS, review
from nav.traffic import positions


class RefreshTest(unittest.TestCase):
    def setUp(self):
        sample=mission_finish_test.ReviewTest()
        with patch.object(mission_finish_test,'Explorer',Explorer):
            sample.setUp()
        self.e=sample.e
        self.addCleanup(self.e.worker.shutdown)
        self.ss,self.gg,self.pending=sample.states,sample.grids,sample.pending
        self.log=[]
        self.e.traffic=SimpleNamespace(log=self.log,canceling={})
        for j in (2,3,4):
            for i in self.ss:
                self.ss[i]['stamp']=self.gg[i]['stamp']=j*NS
            self.row=self.e.compute(j*NS,self.ss,self.gg,self.pending)[0]
        self.e.slot=4*NS
        self.e.next=5*NS
        for g in self.gg.values():
            g['stamp']+=100_000_000

    def poll(self,ms):
        t=4*NS+ms*1_000_000
        for s in self.ss.values():
            s['stamp']=t
        return self.e.obsolete(t,self.ss,self.gg,self.pending)

    def submit(self):
        self.assertIsNone(self.poll(200))
        return self.e.refresh['job']

    def test_accepted_then_real_cancellation(self):
        old=list(self.e.empty_views)
        self.submit().result(timeout=2)
        i=self.poll(300)
        self.assertIn(i,self.pending)
        self.assertEqual(self.log[-1][3]['status'],'request_cancel')
        self.assertEqual(list(self.e.empty_views),old)
        self.assertFalse(self.e.verify_cancel)
        self.e.on_cancel(i,self.pending.pop(i),4*NS+310_000_000)
        self.assertEqual(self.e.verify_cancel,{i:i})
        self.ss[i]['status']='canceled'
        r=self.e.step(4*NS+320_000_000,self.ss,self.gg,self.pending,None,self.log,rotate=lambda _:11)
        self.assertIsNone(r)
        self.assertEqual(self.e.scans,{i:11})

    def test_ordinary_future_not_consumed(self):
        self.e.job=Future()
        self.assertIsNone(self.poll(100))
        self.assertIsNone(self.e.refresh)
        self.e.job.set_result((self.row,[],{'tb1':object()}))
        self.assertIsNone(self.poll(200))
        self.assertIsNone(self.e.refresh)

    def test_changed_uuid(self):
        self.submit().result(timeout=2)
        for s in self.ss.values():
            s['uuid']='changed'
        self.assertIsNone(self.poll(300))
        self.assertEqual(self.log[-1][3]['status'],'live_veto')

    def test_snapshot_is_private_and_newer_receipt_vetoes(self):
        job=self.submit()
        for g in self.gg.values():
            g['stamp']+=200_000_000
            g['cells'][-1600:]=[-1]*1600
        job.result(timeout=2)
        self.assertIsNone(self.poll(400))
        self.assertEqual(self.log[-1][3]['status'],'superseded')
        self.e.refresh['job'].result(timeout=2)
        self.assertIsNone(self.poll(500))
        self.assertFalse(self.e.empty_views)

    def test_deadline_does_not_slide(self):
        self.submit().result(timeout=2)
        self.assertIsNone(self.poll(1000))
        self.assertIsNone(self.e.requested)

    def test_disconnected_seed(self):
        for g in self.gg.values():
            g['cells'][80*160+84]=100
        self.submit().result(timeout=2)
        self.assertIsNone(self.poll(300))
        self.assertFalse(self.e.empty_views)

    def test_disallow_no_prior_success(self):
        self.e.alloc.history.clear()
        self.assertIsNone(self.poll(100))
        self.assertIsNone(self.e.refresh)


def measured(name):
    """Use recorded grid updates at decision return, not synthetic delayed frames.
    Positions are those at slot start. Actual subsequent pose/UUID gates are not inferred.
    """
    root=Path('/media/study/deploy06')/name
    starts={int(i):v for i,v in json.loads((root/'order.json').read_text())['starts'].items()}
    events=json.loads((root/'trial.json').read_text())['events']
    selected=[e for e in events if e[2]=='decision' and e[3].get('empty_reviews')==3]
    grids={}
    with gzip.open(root/'maps.jsonl.gz','rt') as f:
        lines=iter(f)
        current=json.loads(next(lines))
        for slot,_,_,row,delay in selected:
            while current and current[0]<=slot+delay:
                _,i,m=current
                grids[i]=m
                line=next(lines,None)
                current=json.loads(line) if line else None
            ss={i:dict(x=x,y=y) for i,(x,y) in enumerate(row['stationary_poses'],1)}
            result,work=review(grids,starts,positions(starts,ss))
            print(name,slot/NS,delay/1e6,round(work/1e6,1),result,flush=True)


if __name__=='__main__':
    measured('joint-w1')
    measured('joint-w3')
