"""Clock v2 release, successor and receipt checks; no simulator or ROS process."""
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import runpy
from shutil import copy2
from tempfile import TemporaryDirectory, NamedTemporaryFile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from . import batch, batch_ns as ns, plan, audit


class ClockBatchTests(unittest.TestCase):
    def test_identity_and_v1_refusal(self):
        with ns.version():
            pilot=plan.manifest('tb8pns18','pilot',2026135101)
            formal=plan.manifest('tb8mns18','formal',2026137101,witnesses=['tb8pns18'])
            self.assertEqual(len(formal['slots']),72)
            self.assertEqual(''.join(s['arm'] for s in pilot['slots']),'ABFCEDDECFBA')
            with self.assertRaises(ValueError):
                ns.gate(['tb8pil18'])
            with self.assertRaises(ValueError):
                ns.gate(['tb8pns18','tb8pil18'])
            with self.assertRaises(ValueError):
                ns.execute(ns.OLD,pilot,pilot['slots'][0])
            with self.assertRaises(ValueError):
                plan.manifest('tb8pns18','pilot',2026131101)

    def test_receipt_requires_actual_v2_marker(self):
        for c in ('C1','C2'):
            slot = dict(coordination_variant=c,session=45)
            identity = dict(coordination_variant=c,session_id=45)
            stamp = dict(identity,clock_revision=ns.CLOCK,clock_scope=ns.SCOPE)
            final = dict(identity,permit_epochs=19,normalized_issue_epochs=7)
            self.assertEqual(ns.clock_evidence(slot,[stamp],[final])['permit_epochs'],19)
            with self.assertRaises(ValueError):
                ns.clock_evidence(slot,[dict(stamp,clock_revision='other')],[final])
            with self.assertRaises(ValueError):
                ns.clock_evidence(slot,[stamp],[dict(final,session_id=46)])
        self.assertEqual(ns.clock_evidence(dict(coordination_variant='C0'),[],[]),
                         {'clock_revision':'C0-original'})
        with self.assertRaises(ValueError):
            ns.clock_evidence(dict(coordination_variant='C0'),[stamp],[final])

    def test_dry_admission_successor_and_single_dispatch(self):
        with TemporaryDirectory(dir=batch.RUNS,prefix='tb8-') as tmp,ns.version():
            task=Path(tmp)/'tb8pns18'
            spec=plan.manifest(task.name,'pilot',2026135101)
            def prebuilt(cmd,log):
                self.assertIn('--build-only',cmd)
                copy2(batch.RUNS/'tb98pilot/observe/.exp02-native-contacts',task/'observe')
            with (patch.object(batch.t98.layouts,'original_invoke',prebuilt),
                  patch.object(batch.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                batch.prepare_task(task,spec)
                replacement=dict(spec['slots'][1],identity='d1f1a1c1r',session=2026135202)
                batch.run.save(task/'d1f1a1c1r.retry.json',replacement)
                batch.prepare_task(task,spec,successor=replacement)
            for slot in [*spec['slots'],replacement]:
                case = (task/slot['identity']).relative_to(batch.REPO)
                ready=batch.read(task/'prepared'/f'{case.name}.json')['ready']
                self.assertFalse(ready['execution_authorized'])
                ns.check_clock(task,slot,ready)
                self.assertEqual(audit.validate_order(case,ready),ready['exp08'])
                self.assertEqual(ready['exp08_clock'],ns.clock(task))
            with patch.object(batch.t98,'execute') as host,patch.object(batch.signal,'signal'):
                batch.dispatch(task,spec,SimpleNamespace(action='run',limit=1))
                host.assert_called_once_with(task,spec['slots'][0])
            self.assertNotIn('CLOCK_REVISION', ns.ORIGINAL.read_text())
            self.assertIn(ns.CLOCK,(task/'clock-coordinator.py').read_text())
            self.assertFalse((task/'execution.jsonl').exists())


def check_boot(task):
    """Exercise host-side mounting in a temporary unreleased READY. Do not execute bwrap."""
    slots=batch.read(task/'plan.json')['slots']
    for arm in ('A','B','C'):
        slot=next(s for s in slots if s['arm']==arm)
        ready=batch.read(task/'prepared'/(slot['identity']+'.json'))['ready']
        with NamedTemporaryFile('w',dir=batch.RUNS) as f:
            json.dump(ready,f);f.flush()
            path = Path(f.name)
            cmd=[str(task/'shim/bwrap'),'--chdir','/mnt','/bin/bash','-c','\nexec "$@"',
                 '/mnt/net01/boot_network.py','--ready','/mnt/'+batch.run.relative(path)]
            with (patch('sys.argv',cmd),patch.dict(os.environ,EXP02_HOST_READY=f.name),
                  patch.object(os,'execv') as invoke):
                runpy.run_path(str(task/'shim/bwrap'),run_name='__main__')
            argv=invoke.call_args.args[1]
            target='/mnt/tools/exp08/coordinator.py'
            if arm=='A':
                if target in argv:
                    raise ValueError('C0 acquired the new coordinator')
            elif argv[argv.index(target)-2:argv.index(target)]!=['--ro-bind',str(task/'clock-coordinator.py')]:
                raise ValueError('Unbound clock coordinator')
            if '/mnt/workspace/gz01/run_case.py' not in argv:
                raise ValueError('Missing T98 runner')
            print(arm, 'C0-original' if arm=='A' else target)


if __name__=='__main__':
    unittest.main()
