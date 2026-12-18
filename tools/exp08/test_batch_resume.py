"""Dry continuation and scoped mount checks. No ROS or simulator launches."""
from contextlib import redirect_stdout
from io import StringIO
import os
from pathlib import Path
import runpy
from shutil import copy2
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from . import audit, batch, batch_resume as resume, plan
from .test_batch_ns import check_boot


class ResumeTests(unittest.TestCase):
    def test_ring_only(self):
        with resume.version():
            task = batch.RUNS/resume.NAME
            spec = plan.manifest(task.name,'pilot',resume.FIRST)
            resume.check(task,spec)
            self.assertEqual(spec['slots'],[dict(s,index=i,session=resume.FIRST+i-1)
                for i,s in enumerate(resume.ORIGINAL['slots'][6:],1)])
            with self.assertRaises(ValueError):
                resume.check(task,resume.ORIGINAL)
            with self.assertRaises(ValueError):
                resume.check(task,dict(spec,slots=list(reversed(spec['slots']))))

    def test_sealed_ring_mount_and_single_dispatch(self):
        with (TemporaryDirectory(dir=batch.RUNS,prefix='tb8-') as tmp,
              patch.object(resume,'NAME',Path(tmp).name),resume.version()):
            task = Path(tmp)
            task.rmdir()
            spec = plan.manifest(task.name,'pilot',resume.FIRST)
            def prebuilt(cmd,log):
                self.assertIn('--build-only',cmd)
                copy2(batch.RUNS/'tb98pilot/observe/.exp02-native-contacts',task/'observe')
            with (patch.object(batch.t98.layouts,'original_invoke',prebuilt),
                  patch.object(batch.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                batch.prepare_task(task,spec)
                check_boot(task)
            for slot in spec['slots']:
                case = (task/slot['identity']).relative_to(batch.REPO)
                ready = batch.read(task/'prepared'/f'{case.name}.json')['ready']
                self.assertFalse(ready['execution_authorized'])
                self.assertEqual(audit.validate_order(case,ready),ready['exp08'])
                self.assertEqual(ready['exp08_stop']['prior_index'],slot['index']+6)
                self.assertEqual(ready['exp02']['source_bindings'][ready['exp08_stop']['sidecar']],
                                 batch.run.digest(task/'time_controller.py'))
            with patch.object(batch.t98,'execute') as host,patch.object(batch.signal,'signal'):
                batch.dispatch(task,spec,SimpleNamespace(action='run',limit=6))
                host.assert_called_once_with(task,spec['slots'][0])
            self.assertIn('t98-stop-request.json',(task/'t98-runner.py').read_text())
            directory = '/mnt/' + str(case) + '.time-control'
            shim = task/'shim/bwrap'
            sidecar = '/mnt/net01/time_controller.py'
            cmd = [str(shim),'--chdir','/mnt','python3','-B',sidecar,
                   '--ack-socket',directory+'/ack.sock','--output',directory+'/coordinator.json',
                   '--session-id',str(slot['session']),'--execution-profile',ready['network']['execution_profile']]
            path = task/'test-ready.json'
            batch.run.save(path,ready)
            with (patch.dict(os.environ,EXP02_HOST_READY=str(path)),patch('sys.argv',cmd),
                  patch.object(os,'execv') as invoke):
                runpy.run_path(str(shim),run_name='__main__')
                self.assertEqual(invoke.call_args.args[1][1:4],['--ro-bind',str(task/'time_controller.py'),sidecar])
                cmd[-3]='123'
                with self.assertRaises(RuntimeError):
                    runpy.run_path(str(shim),run_name='__main__')
