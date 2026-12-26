"""Profile selection only. No planning, launching or archiving."""
from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import __main__ as entry


class EntryTest(unittest.TestCase):
    def test_plan(self):
        args = '--task tbcase --arm good plan --case x1f1a2 1 2 --reuse-build tbd2001'.split()
        self.assertEqual(entry.arguments(args),('light',args))
        self.assertEqual(entry.arguments(['--profile','compact',*args]),('compact',args))
        for options in ([],['--arm','poor']):
            with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                entry.arguments(['--task','tbcase',*options,'plan'])

    def test_sealed(self):
        with TemporaryDirectory() as folder,patch.object(entry.hold.stable.study,'REPO',Path(folder)):
            task = Path(folder)/'local-runs/tbcase'
            task.mkdir(parents=True)
            base = '--task tbcase --arm load:240'.split()
            for profile,other in [('compact','light'),('light','compact')]:
                (task/'plan.json').write_text(json.dumps({'tb_light':{'profile':profile}}))
                for args in ([*base,'run','--keep-raw'],[*base,'archive','x1f1a2'],
                             ['--evaluate','load:240',str(task/'x1f1a2')]):
                    with self.subTest(profile=profile,args=args):
                        self.assertEqual(entry.arguments(args),(profile,args))
                        self.assertEqual(entry.arguments([*args,'--profile',profile]),(profile,args))
                        with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                            entry.arguments([*args,'--profile',other])
