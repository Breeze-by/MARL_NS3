"""Dry queue work order, read-only relay import and completion receipt checks."""
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
from shutil import copy2
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import audit, batch, batch_queue as queue, batch_resume as resume
from .relay_journal import relay_journal


class QueueTests(unittest.TestCase):
    def test_last_slot_and_boot_mount(self):
        with (TemporaryDirectory(dir=batch.RUNS,prefix='tb8-') as tmp,
              patch.object(queue,'NAME',Path(tmp).name)):
            task = Path(tmp)
            task.rmdir()
            spec = queue.schedule()
            slot, = spec['slots']
            self.assertEqual(slot,dict(queue.previous.schedule()['slots'][1],
                                       index=1,session=2026141101))
            with self.assertRaises(ValueError):
                queue.check(task,queue.previous.schedule())
            def prebuilt(cmd,log):
                self.assertIn('--build-only',cmd)
                copy2(queue.PRIOR/'observe/.exp02-native-contacts',task/'observe')
            with (queue.version(),patch.object(batch.t98.layouts,'original_invoke',prebuilt),
                  patch.object(batch.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                batch.prepare_task(task,spec)
            case = (task/slot['identity']).relative_to(batch.REPO)
            ready = batch.read(task/'prepared'/f'{case.name}.json')['ready']
            with resume.version():
                self.assertEqual(audit.validate_order(case,ready),ready['exp08'])
            self.assertFalse(ready['execution_authorized'])
            self.assertEqual(ready['exp08_journal']['revision'],queue.REVISION)
            for proof in (queue.PROOF,queue.previous.PROOF):
                self.assertIn(batch.run.relative(proof),ready['exp02']['source_bindings'])
            path = task/'test-ready.json'
            batch.run.save(path,ready)
            # Exercise bwrap's actual boot-site mounts with a read-only import
            # probe as the executable. No boot or relay main function is called.
            script = '''export PYTHONPATH=/mnt/net01:/mnt/workspace/gz01:/mnt/workspace/src/multi_robot_exploration
set -- /usr/bin/python3 -B -c 'from tools.exp08.relay import base
print(base.REVISION)'
exec "$@"'''
            revision = subprocess.check_output([task/'shim/bwrap','--ro-bind','/','/',
                '--ro-bind',batch.REPO,'/mnt','--chdir','/mnt','/bin/bash','-c',script,
                '/mnt/net01/boot_network.py','--ready','/mnt/'+batch.run.relative(path)],
                env=dict(os.environ,EXP02_HOST_READY=str(path)),text=True)
            self.assertEqual(revision.strip(),queue.REVISION)

    def test_receipt_requires_both_markers_and_saved_count(self):
        with TemporaryDirectory() as tmp:
            case = Path(tmp)
            path = case/'exp08-relay.jsonl'
            with relay_journal(path,17) as log:
                for kind in ('relay_start','relay_end'):
                    log.write(json.dumps(dict(kind=kind,journal_revision=queue.REVISION))+'\n')
            counts = dict(relay_start=1,relay_end=1)
            self.assertEqual(queue.journal_evidence(case,17,counts)['journal_rows'],2)
            with self.assertRaises(ValueError):
                queue.journal_evidence(case,17,dict(counts,graph=1))
            with self.assertRaises(ValueError):
                queue.journal_evidence(case,18,counts)
            path.write_text(path.read_text().replace(queue.REVISION,'old',1))
            with self.assertRaises(ValueError):
                queue.journal_evidence(case,17,counts)
