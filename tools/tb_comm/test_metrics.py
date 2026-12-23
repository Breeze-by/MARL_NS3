import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from .metrics import goal_times, headquarters, trajectories
from .summarize import COUNTS, classify, paired, summary


class MetricsTest(unittest.TestCase):
    def test_permission_not_reply_and_window_censoring(self):
        actions = dict(a=dict(request_g=25,accepted=True,response_g=26),
                       b=dict(request_g=35,accepted=True,response_g=36))
        events = [dict(uuid='a',kind='accepted',sim_ns=25_500_000_000),
                  dict(uuid='a',kind='revoked',sim_ns=33_000_000_000),
                  dict(uuid='b',kind='accepted',sim_ns=35_500_000_000)]
        row,local,replies = goal_times(actions,events,20,35.25)
        self.assertEqual((local,replies),([.5],[1]))
        self.assertEqual(row,dict(requests=2,pre_request_s=5,pending_s=.75,idle_s=2,no_goal_s=7.75))

    def test_no_idle_robot_and_missing_do_not_imply_expiry(self):
        def guard(stamp,blocked):
            return dict(kind='hq_dispatch_deferred',sim=25,blocked_robots=blocked,
                        stale_maps={'/merge_map':stamp},missing_routes=[],cancelling=[])
        events = [dict(kind='hq_safety_applied',map_age_limit_s=4),
                  guard(20,[]), guard(None,['tb1']), guard(20,['tb1','tb2'])]
        with TemporaryDirectory() as folder:
            log = Path(folder)/'allocation-events.jsonl'
            log.write_text('\n'.join(map(json.dumps,events)))
            row = headquarters(log,20,30)
        self.assertEqual(row['deferred_decisions'],2)
        self.assertEqual(row['blocked_robot_slots'],3)
        self.assertEqual(row['expired_map_decisions'],1)
        self.assertIsNone(row['route_age_mean_s'])

    def test_rotation_and_shared_cells(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/'trajectories.csv'
            path.write_text('sim_s,robot,x,y,speed_xy,angular_z\n'+''.join(
                f'{t},tb{i},{x},0,0,{w}\n' for t in (20,20.25)
                for i,x,w in ((1,.01,0),(2,.24,.1),(3,-.01,0))))
            row = trajectories(path,20,20.25,{'tb1':20.125})
        self.assertEqual(row['stationary_s'],.5)
        self.assertEqual(row['stationary_after_fault_s'],.125)
        self.assertEqual(row['trajectory_overlap'],.5)

    def test_control_and_non_hit(self):
        def row(arm,control,phase,t95,t98):
            return dict(dict.fromkeys(COUNTS,0),block='w1',task=arm,phase=phase,
                        outcome='reached' if t98 else 'not_reached_within_budget',
                        qualified=True,arm=arm,control=control,T95_s=t95,T98_s=t98,
                        maps_eligible=20,maps_dropped=0,plans_eligible=0,plans_dropped=0)
        rows = paired([row('d0',None,'delay',30.,60.),row('d3','d0','delay',33.,None),
                       row('j1','d3','jitter',32.,55.),row('l1','d3','loss',36.,62.)])
        _,delay,jitter,loss = summary(rows)
        self.assertEqual(delay['mean_delta_T95_s'],3)
        self.assertEqual(jitter['mean_delta_T95_s'],-1)
        self.assertEqual(loss['paired_control_hits'],0)
        self.assertEqual(loss['n_pairs'],1)
        self.assertIsNone(loss['mean_delta_T98_s'])
        self.assertIsNone(loss['plans_loss_rate'])

        rows[1].update(outcome='engineering_error',qualified=False,T95_s=None)
        extra = row('d3',None,'supplemental',31.,57.)
        extra['task'] = 'tbc21s03'
        second = dict(rows[1],block='x1',task='x1d3',outcome='reached',qualified=True,T95_s=30,T98_s=45)
        other = dict(rows[2],block='x1',task='x1j1',T95_s=31,T98_s=49)
        _,delay,jitter,loss = summary(paired(rows+[extra,second,other]))
        self.assertEqual((delay['completed'],delay['qualified']),(2,1))
        self.assertEqual((jitter['n_pairs'],jitter['with_supplement_n_pairs']),(1,2))
        self.assertEqual(jitter['mean_delta_T98_s'],4)
        self.assertEqual(jitter['with_supplement_mean_delta_T98_s'],1)
        self.assertEqual(loss['with_supplement_mean_delta_T98_s'],5)
        self.assertEqual(rows[3]['with_supplement_control_task'],'tbc21s03')

    def test_protection_precedes_coverage_hit(self):
        self.assertEqual(classify(dict(coverage=dict(status='reached',T98_s=45,quality_valid_samples=1)),
                                  dict(metrics_qualified=True,protection_halts=1)), 'protection')
