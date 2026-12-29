"""Sealed Light profiles, clocks and subprocess routing. No simulation."""
from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import __main__ as entry
from tools.tb_rate import __main__ as rate


class EntryTest(unittest.TestCase):
    def test_plan(self):
        for mode in ('good','load:240'):
            args = f'--task tbcase --arm {mode} plan --case x1f1a2 1 2 --reuse-build tbd2001'.split()
            self.assertEqual(entry.arguments(args),('light',args,entry.GRID))
            self.assertEqual(entry.arguments(['--profile','compact',*args]),('compact',args,entry.GRID))
        self.assertEqual(entry.GRID['goal_ttl_ns'],1_000_000_000)
        self.assertEqual(entry.GRID['scheduled_attempts'],119)
        slots = entry.grid.schedule_ns(entry.GRID['period_ms']/1000)
        self.assertEqual((slots[0],slots[-1]),(21_000_000_000,139_000_000_000))
        for option in ('--period-ms=500','--period-s=2'):
            with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                entry.arguments([*args,option])
        for options in ([],['--arm','poor']):
            with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                entry.arguments(['--task','tbcase',*options,'plan'])

    def test_sealed(self):
        with TemporaryDirectory() as folder,patch.object(entry.hold.stable.study,'REPO',Path(folder)):
            task = Path(folder)/'local-runs/tbcase'
            task.mkdir(parents=True)
            base = '--task tbcase --arm load:240'.split()
            for profile,other in [('compact','light'),('light','compact')]:
                for period,config in ((5,None),(1,entry.GRID)):
                    plan = dict(tb_light=dict(profile=profile),tb_wifi=dict(mode='load:240'),decision_period_s=period)
                    if config:
                        plan['tb_rate'] = config
                    (task/'plan.json').write_text(json.dumps(plan))
                    for args in ([*base,'run','--keep-raw'],[*base,'archive','x1f1a2'],
                                 ['--evaluate','load:240',str(task/'x1f1a2')]):
                        with self.subTest(profile=profile,period=period,args=args):
                            self.assertEqual(entry.arguments(args),(profile,args,config))
                            self.assertEqual(entry.arguments([*args,'--profile',profile]),(profile,args,config))
                            with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                                entry.arguments([*args,'--profile',other])

    def test_study_period_requires_study_entry(self):
        plan = dict(tb_light=dict(profile='light'),tb_wifi=dict(mode='good'),
                    decision_period_s=.3,tb_rate=entry.grid.settings(300))
        self.assertEqual(rate.sealed_grid(plan),plan['tb_rate'])
        with self.assertRaises(ValueError):
            entry.sealed_grid(plan)
        with self.assertRaises(ValueError):
            entry.sealed_grid(dict(plan,decision_period_s=1))

    def test_compact_load_physical_and_audit_use_standard_entry(self):
        module = 'tools.tb_light'
        cmd = rate.invoke_command(['python','-B','tools/exp02/run.py','--task','tbcase','run','x1f1a2'],module)
        self.assertEqual(cmd[2:5],['-m',module,'--physical'])
        plan = dict(tb_rate=entry.GRID,tb_light=dict(profile='compact'),tb_wifi=dict(mode='load:240'),
                    decision_period_s=1)
        with self.assertRaises(ValueError):
            rate.sealed_grid(plan)
        with (patch.object(rate.study,'read',side_effect=[plan,dict(ready=plan)]),
              patch.object(rate.study.run,'main',return_value=2),patch.object(sys,'argv',cmd[3:])):
            self.assertEqual(entry.main(),2)
        audit = ['bash','net01/ros-python.sh','-m',module,'--evaluate','load:240','local-runs/tbcase/x1f1a2']
        self.assertEqual(rate.invoke_command(audit,module),audit)
