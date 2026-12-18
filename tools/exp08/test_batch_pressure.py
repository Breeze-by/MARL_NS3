"""Verify pressure-only orders and the independent evaluator without simulation."""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import audit, batch, batch_pressure as pressure, batch_resume as resume


class PressureTests(unittest.TestCase):
    def test_registered_only(self):
        task = batch.RUNS/pressure.NAME
        spec = pressure.check(task,pressure.schedule())
        self.assertEqual(''.join(s['arm'] for s in spec['slots']),'EFFE')
        self.assertEqual([s['session'] for s in spec['slots']],list(range(2026139101,2026139105)))
        with self.assertRaises(ValueError):
            pressure.check(task,dict(spec,slots=spec['slots'][::-1]))
        with self.assertRaises(ValueError):
            pressure.check(pressure.REFERENCE,spec)

    def test_ring_runtime_and_independent_audit(self):
        with TemporaryDirectory(dir=batch.RUNS,prefix='tb8-') as tmp:
            task = Path(tmp)/pressure.NAME
            spec = pressure.schedule()
            def prebuilt(cmd,log):
                self.assertIn('--build-only',cmd)
                copy2(pressure.REFERENCE/'observe/.exp02-native-contacts',task/'observe')
            with (pressure.version(),patch.object(batch.t98.layouts,'original_invoke',prebuilt),
                  patch.object(batch.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                batch.prepare_task(task,spec)
                first = spec['slots'][0]
                successor = dict(first,identity=first['identity']+'r',session=first['session']+100)
                batch.run.save(task/(successor['identity']+'.retry.json'),successor)
                batch.prepare_task(task,spec,successor=successor)
            for path in ('clock-coordinator.py','time_controller.py','t98-runner.py','shim/bwrap'):
                self.assertEqual((task/path).read_bytes(),(pressure.REFERENCE/path).read_bytes())
            # batch_resume --evaluate is a fresh process without pressure.version().
            with resume.version():
                for slot in [*spec['slots'],successor]:
                    case = (task/slot['identity']).relative_to(batch.REPO)
                    ready = batch.read(task/'prepared'/f'{case.name}.json')['ready']
                    self.assertFalse(ready['execution_authorized'])
                    self.assertEqual(audit.validate_order(case,ready),ready['exp08'])
                    self.assertEqual(ready['exp08']['stage'],'pressure')
                    pressure.ns.check_clock(task,slot,ready)
                    bound = batch.run.file_bindings(pressure.sources()+[task/'time_controller.py'])
                    self.assertLessEqual(bound.items(),ready['exp02']['source_bindings'].items())
