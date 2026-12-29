"""Pure decision/clock cases. No simulation or experiment files."""
import io
from pathlib import Path
import unittest
from unittest.mock import patch

from . import report
from .report import NS, rate_status, summarize, timing


class RateTest(unittest.TestCase):
    def test_missing_closure_reads_outer_receipts_only(self):
        task = Path('tbrate')
        schedule = dict(task=task.name,case='p1',session='123',period_ms='500')
        records = ('{"state":"HOST_EXITED","slot":"p1","returncode":1}\n'
                   '{"state":"UNQUALIFIED_PRESERVED","slot":"p1","error":"no closure"}\n')
        final = dict(session_id=123,failure='fixed_attempt_entry_ACK_wall_timeout')
        outer = {task/'p1.host-exit.json':dict(controlled_time=dict(coordinator_final=final))}
        for progress in ({},dict(state='REVIEWED_SKIP',identity='p1',session=123,
                                 original_state='UNQUALIFIED_PRESERVED',reason='preserve')):
            outer[task/'progress.jsonl'] = progress
            with patch.object(Path,'open',autospec=True,return_value=io.StringIO(records)) as opened, \
                    patch.object(report,'read',side_effect=outer.__getitem__):
                row,slots,goals = report.inspect(task,schedule)
            opened.assert_called_once_with(task/'execution.jsonl')
            self.assertEqual((row['evidence'],row['rate_status']),('outer_only','closure_missing'))
            self.assertEqual(row['clock_fault'],final['failure'])
            self.assertFalse(row['qualified'] or slots or goals)
            self.assertNotIn('T98_s',row)
            self.assertNotIn('applied',row)

    def test_clock_wait_and_stop(self):
        # At P=0.1 the 400 ms host budget expires before a delayed next
        # physical step. The second callback ends exactly at R92 /clock,
        # but its ACK follows. The last callback overlaps early stop.
        p = NS//10
        g = 20*NS+p
        attempts = [dict(planned_sim_ns=g+i*p,actual_sim_ns=g+i*p,attempted=True,
                         monotonic_ns=s,callback_return_monotonic_ns=t,callback_return_sim_ns=g+i*p)
                    for i,(s,t) in enumerate([(0,4*p),(5*p,8*p),(9*p,10*p)])]
        records = []
        for slot,wall in [(g,0),(g+p,5*p),(g+2*p,8*p),(g+3*p,10*p)]:
            records.extend([['actual_clock',wall,0,slot],['post_physics_ACK',wall+1,0,True,slot-p,slot]])
        coordinator = dict(records=records,final=dict(token_wall_period_ns=40_000_000))
        a,b,c = timing(attempts,{},coordinator,p,g+2*p+p//2)
        self.assertTrue(a['host_overrun'])
        self.assertFalse(a['late_clock'])
        self.assertTrue(b['late_clock'])
        self.assertFalse(b['late_ack'])
        self.assertNotIn('late_clock',c)
        self.assertNotIn('late_ack',c)

    def test_rejection_and_team_frequency(self):
        p = NS//10
        commands = [dict(request_g=20.1,decision_id=1,port_refusal=True,age_s=.1,other_guard=flag)
                    for flag in (True,False)]
        commands.append(dict(request_g=20.1,decision_id=1,accepted_g=20.18,accept_age_s=.08))
        applied = {1:dict(allocation_start_sim=20.1,state='applied',choices=[0,1,2]),
                   2:dict(allocation_start_sim=20.2,state='applied',choices=[-2,-2,-1])}
        row = summarize([],commands,applied,21*NS,p,True)
        self.assertEqual([row[k] for k in ('team_decision_hz','dispatch_hz','request_hz','accepted_hz')],
                         [2,1,3,1])
        self.assertEqual((row['ttl_refused'],row['port_refused'],row['nav2_rejected']),(1,2,0))
        self.assertEqual(rate_status(row),'goal_deadline')

    def test_outcome_is_not_deadline(self):
        row = dict(motion_faults='',gate_fault=None,clock_fault=None,outcome='not_reached_within_budget',
                   qualified=True,started=True,pacing_pass=True,applied=2,host_overrun=1,
                   late_clock=0,late_ack=0,expected_next=1,host_overrun_n=2,late_clock_n=1,late_ack_n=1)
        self.assertEqual(rate_status(row),'qualified_overrun')
        self.assertEqual(rate_status(dict(row,host_overrun=0)),'within_budget')
        self.assertEqual(rate_status(dict(row,qualified=False,pacing_pass=False)),'pacing_failure')
        self.assertEqual(rate_status(dict(row,qualified=False,started=False)),'startup_failure')
        self.assertEqual(rate_status(dict(row,qualified=False,ttl_refused=12,
                                         clock_fault='fixed_attempt_entry_ACK_wall_timeout')),'slot_gate')
        self.assertEqual(rate_status(dict(row,qualified=False,ttl_refused=109,
                                         clock_fault='actual_clock_progress_wall_timeout')),'clock_failure')
        self.assertEqual(rate_status(dict(row,qualified=False,late_acceptance=1,
                                         error='tb1 motion stopped: late_goal_acceptance',
                                         clock_fault='actual_clock_progress_wall_timeout')),'late_goal_acceptance')
