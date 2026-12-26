"""Offline cases for ownership, cadence, mixed TF and publication reconciliation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from . import uplink


def transform(parent,child):
    return SimpleNamespace(header=SimpleNamespace(frame_id=parent),child_frame_id=child)


def published(record):
    if record is not None:
        record[-1] = True
        return True
    return False


class UplinkTest(unittest.TestCase):
    def test_feedback(self):
        gate = uplink.Uplink('light')
        def send(ms,uid,recoveries=0,owner='A'):
            return published(gate.feedback(uplink.START_NS+ms*1_000_000,owner,uid,recoveries))
        self.assertTrue(send(0,'A'))
        self.assertFalse(send(99,'A'))
        self.assertTrue(send(100,'A'))
        self.assertTrue(send(101,'A',1))
        self.assertTrue(send(101,'B',owner='B'))
        self.assertFalse(send(102,'A',2,owner='B'))
        self.assertFalse(send(103,'B',owner='B'))
        self.assertTrue(send(104,'B',1,owner='B'))
        self.assertFalse(send(205,'B',2,owner=None))

    def test_bridge_witness(self):
        left,right = [transform(*edge) for edge in sorted(uplink.WHEELS)]
        pose = transform('map','odom')
        start = uplink.START_NS
        for profile in ('compact','light'):
            gate = uplink.Uplink(profile)
            tf = [published(gate.tf(start,edges)) for edges in ([left],[left,right],[pose],[pose,right])]
            self.assertEqual(tf,[True]*4 if profile=='compact' else [False,False,True,True])
            fb = [published(gate.feedback(start+i,'A','A',0)) for i in (0,1,100_000_000)]
            self.assertEqual(fb,[True,profile=='compact',True])
            port = dict(to_sim={'/tb1/tf':sum(tf),'/tb1/navigate_to_pose/_action/feedback':sum(fb)},
                        motion=dict(events=[dict(kind='pending',uuid='A')]),
                        feedback_publications=[None]*sum(fb))
            with TemporaryDirectory() as folder:
                case = Path(folder)
                uplink.save(case,42,profile,dict(tb1=SimpleNamespace(uplink=gate)))
                report = case/'robot-ports.json'
                report.write_text(json.dumps(dict(session_id=42,robots=dict(tb1=port))))
                counts = uplink.verify(case,profile,start+100_000_000)['robots']['tb1']
                self.assertEqual(counts['feedback']['arrived'],2)
                self.assertEqual(counts['tf']['mixed'],1)
                port['to_sim']['/tb1/tf'] -= 1
                report.write_text(json.dumps(dict(session_id=42,robots=dict(tb1=port))))
                with self.assertRaisesRegex(ValueError,'publication count mismatch'):
                    uplink.verify(case,profile,start+100_000_000)
