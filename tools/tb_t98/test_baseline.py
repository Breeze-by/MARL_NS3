"""No simulation. Only the isolated order test needs local navigation inputs."""
from contextlib import redirect_stdout
from io import StringIO
import os
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import baseline as release
from .baseline import batch, read, run


class BaselineTests(unittest.TestCase):
    def test_only_f1a2c0(self):
        for case in ('d1f0a2','d1f1a1','d1f1a2c2'):
            with self.subTest(case=case), self.assertRaises(ValueError):
                release.schedule('tbtest', [(case, 4, 5)])
        manifest = release.schedule('tbtest', [('r10f1a2', 4, 5)])
        slot, = manifest['slots']
        self.assertEqual((slot['frontier_variant'], slot['assignment_variant'],
                          slot['coordination_variant']), ('F1','A2','C0'))
        self.assertNotEqual(manifest, batch.schedule('tbtest', [('r10f1a2', 4, 5)]))

    def test_seal_and_mount(self):
        root = release.REPO/'local-runs'
        template = read(release.TEMPLATE)
        self.assertIsNone(template['root_review'])
        self.assertEqual(template['status'], 'WAFFLE_F1_A2_C0_TEMPLATE')
        with TemporaryDirectory(dir=root,prefix='tbv-') as tmp:
            task = Path(tmp)
            task.rmdir()

            def observer(cmd, log):
                self.assertIn('--build-only', cmd)
                (task/'observe/.exp02-native-contacts').write_text('test fixture')

            with (patch.object(batch.layouts,'original_invoke', observer),
                  patch.object(release.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                release.plan(task, release.schedule(task.name, [('b1f1a2', 43, 67)]))
            slot, = read(task/'plan.json')['slots']
            ready = read(task/'prepared/b1f1a2.json')['ready']
            for key in ('execution_authorized','authorized_gz01_execution','authorized_net01_execution'):
                self.assertIs(template[key], False)
                self.assertIs(ready[key], False)
            release.validate_order(task, slot, ready)
            config = dict(ready['exp05_maps'], coordination_variant='C1')
            with self.assertRaises(ValueError):
                release.validate_order(task, slot, dict(ready,exp05_maps=config))
            binds = ready['exp02']['source_bindings']
            for path in (task/'time_controller.py',task/'t98-runner.py',release.TEMPLATE):
                self.assertEqual(binds[run.relative(path)], run.digest(path))
            self.assertIn('t98-stop-request.json',(task/'t98-runner.py').read_text())

            order = task/'test-ready.json'
            run.save(order, ready)
            shim = str(task/'shim/bwrap')
            directory = '/mnt/' + ready['case_relative_phase'] + '.time-control'
            sidecar = '/mnt/net01/time_controller.py'
            cmd = [shim,'--chdir','/mnt','python3','-B',sidecar,
                   '--ack-socket',directory+'/ack.sock','--output',directory+'/coordinator.json',
                   '--session-id','67','--execution-profile',ready['network']['execution_profile']]
            with (patch.dict(os.environ, EXP02_HOST_READY=str(order)), patch('sys.argv',cmd),
                  patch.object(os,'execv') as invoke):
                runpy.run_path(shim,run_name='__main__')
                self.assertEqual(invoke.call_args.args[1][1:4],
                                 ['--ro-bind',str(task/'time_controller.py'),sidecar])
                cmd[-3] = '68'
                with self.assertRaises(RuntimeError):
                    runpy.run_path(shim,run_name='__main__')

    def test_stop_witness(self):
        slot = dict(identity='b1f1a2', session=73)
        window = dict(end=94.65)
        request = dict(session_id=73,pid=51,bound_ns=94_650_000_000,requested_ns=21)
        retired = dict(request,slot_ns=95_000_000_000)
        final = dict(session_id=73,attempt_entry_barrier=dict(next_slot_ns=retired['slot_ns'], retired=retired))
        with patch.object(release, 'read', return_value=dict(final=final)), self.assertRaises(ValueError):
            release.stop_evidence(Path(), slot, 't98_reached', window)
        final['exp08_stop_revision'] = release.STOP
        with patch.object(release, 'read', side_effect=[dict(final=final),request]):
            proof = release.stop_evidence(Path(), slot, 't98_reached', window)
            self.assertEqual(proof['retired'], retired)
        with patch.object(release, 'read', return_value=dict(final=final)), self.assertRaises(ValueError):
            release.stop_evidence(Path(), slot, 'simulation_budget', dict(end=140.))
