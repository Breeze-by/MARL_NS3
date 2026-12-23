"""Only synthetic Waffle evidence and disposable files. No simulation."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import secrets
import shutil
import sys
import unittest
from unittest.mock import patch

from tools import run_archive
from . import __main__ as storage
from .test_audit import evidence


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.task = storage.REPO/'local-runs'/('tba'+secrets.token_hex(4))
        self.task.mkdir()
        self.addCleanup(shutil.rmtree,self.task)
        self.name = 'x2f1a2'
        self.case = self.task/self.name
        self.manifest = storage.schedule(self.task.name,[(self.name,4,5)])
        self.slot, = self.manifest['slots']
        self.plan = self.task/'plan.json'
        self.plan.write_text(json.dumps(self.manifest))
        relative = storage.run.relative
        audit = self.task/'audit'/f'{self.name}.json'
        self.flags = dict(observed_window_qualified=True,positive_contact=False)
        contact = dict(ros_qualified=True,native_qualified=True)
        self.progress = dict(**self.flags,**contact,status='reached',audit=relative(audit),
                             identity=self.name,session=5,baseline=storage.baseline.BASELINE,
                             observer_returncode=0,native_observer_returncode=None)
        self.proof, events, result, host, network = evidence()
        slot = dict(case_relative_repo=relative(self.case),session_id=5,native_evidence_ram='fixture')
        self.proof.update(**slot,all_owners_writers_gone=True,copy_complete=True,disk_raw_retained=True,
                          original_safe_stop=True,owned_requests_closed=True)
        bindings = {relative(self.plan):storage.run.digest(self.plan)}
        ready = dict(exp02=dict(source_bindings=bindings),coordination_variant=dict(source_sha256={}))
        self.prepared = self.task/'prepared'/f'{self.name}.json'
        self.proof_path = self.task/'post-exit'/self.name/'proof.json'
        for path, obj in [
            (self.prepared,dict(slot=slot,ready=ready)),(self.task/'ready'/f'{self.name}.json',ready),
            (self.proof_path,self.proof),(self.case/'result.json',result),
            (self.task/f'{self.name}.host-exit.json',host),(self.task/f'{self.name}.network-integrity.json',network),
            (audit,dict(case=self.name,session=5,**self.flags,contact=contact,runtime=dict(native_shutdown=True),
                        coverage=dict(status='reached',T98_s=18),launch_child_failures=[],
                        gateway=dict(continuity=dict(errors=[]))))]:
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(json.dumps(obj))
        (self.task/'execution.jsonl').write_text(''.join(json.dumps(dict(e,slot=self.name))+'\n' for e in events))
        self.raw = self.case/'network-gateway.json'
        self.raw.write_bytes(b'closed test records\n'*5000)
        self.journal = self.task/f'{self.name}.archive.jsonl'
        self.status = self.task/'archive-status.jsonl'
        self.launch = self.enter_mock(storage.baseline,'execute',self.complete)

    def enter_mock(self, target, attribute, function):
        p = patch.object(target,attribute,side_effect=function)
        self.addCleanup(p.stop)
        return p.start()

    def complete(self, task, slot):
        storage.run.run_batch.append(task/'progress.jsonl',self.name,'AUDITED',**self.progress)

    def cli(self,*args):
        with (patch.object(sys,'argv',['tools.tb_t98','--task',self.task.name,*args]),
              redirect_stdout(StringIO()),redirect_stderr(StringIO())):
            storage.main()

    def test_auto_archive_and_restore_only_disposable_data(self):
        data = self.raw.read_bytes()
        self.cli('run')
        self.assertFalse(self.raw.exists())
        self.assertEqual(storage.read(self.journal)['status'],'archived')
        with patch.object(sys,'argv',['tools.run_archive','restore',str(self.journal)]), redirect_stdout(StringIO()):
            run_archive.main()
        self.assertEqual(self.raw.read_bytes(),data)
        with self.assertRaises(SystemExit) as err:
            self.cli('archive',self.name)
        self.assertEqual(err.exception.code,3)
        self.assertEqual(self.raw.read_bytes(),data)
        entry = storage.base.lines(self.status)[-1]
        self.assertEqual(entry['state'],'ARCHIVE_CONFLICT')
        self.assertEqual(entry['result']['before_bytes'],entry['result']['after_bytes'])
        self.launch.assert_called_once()

    def test_storage_failure_and_retry_do_not_repeat_science(self):
        with patch.object(run_archive,'archive_files',side_effect=OSError('disk full')), self.assertRaises(SystemExit) as err:
            self.cli('run')
        self.assertEqual(err.exception.code,3)
        self.assertEqual(storage.read(self.status)['state'],'ARCHIVE_FAILED')
        prior = storage.read(self.task/'progress.jsonl')
        self.assertEqual(prior['state'],'AUDITED')
        self.cli('run')
        self.cli('archive',self.name)
        self.assertFalse(self.raw.exists())
        self.assertEqual(storage.read(self.task/'progress.jsonl'),prior)
        self.launch.assert_called_once()

    def test_protect_unreached_missing_contacts_and_incomplete_copy(self):
        self.cli('run','--keep-raw')
        self.assertEqual(storage.read(self.status)['state'],'RAW_KEPT')
        for bad in (dict(status='not_reached_within_budget'),dict(status='missing_data'),
                    dict(native_qualified=False),dict(ros_qualified=False),
                    dict(positive_contact=True),dict(observed_window_qualified=False)):
            with self.subTest(bad=bad):
                (self.task/'progress.jsonl').write_text(json.dumps(dict(
                    self.progress,slot=self.name,state='AUDITED',**bad))+'\n')
                self.cli('archive',self.name)
                self.assertEqual(storage.base.lines(self.status)[-1]['state'],'NOT_ELIGIBLE')
        (self.task/'progress.jsonl').unlink()
        self.complete(self.task,self.slot)
        for key in ('all_owners_writers_gone','original_safe_stop','owned_requests_closed','copy_complete'):
            self.proof_path.write_text(json.dumps(dict(self.proof,**{key:False})))
            with self.subTest(key=key), self.assertRaises(SystemExit):
                self.cli('archive',self.name)
        self.assertTrue(self.raw.is_file())
        self.assertFalse(self.journal.exists())

    def test_legacy_order_untouched(self):
        del self.manifest['post_run_archive']
        self.plan.write_text(json.dumps(self.manifest))
        for command in [('run',),('archive',self.name)]:
            with self.assertRaises(SystemExit) as err:
                self.cli(*command)
            self.assertEqual(err.exception.code,2)
        self.launch.assert_not_called()
        self.assertFalse((self.task/'batch.lock').exists())

    def test_selection_uses_canonical_outputs_and_closed_bag_only(self):
        controller = self.case/'endpoints/central/controller'
        controller.mkdir(parents=True)
        (self.case/'controller').symlink_to('endpoints/central/controller')
        trace = controller/'consumer-trace.jsonl'
        trace.touch()
        (self.case/'source-observer-takes.jsonl').symlink_to(self.task/'plan.json')
        (self.case/'launch.log').touch()
        prepared = storage.read(self.prepared)
        prepared['ready']['exp02']['source_bindings'][storage.run.relative(self.raw)] = 'protected'
        self.prepared.write_text(json.dumps(prepared))
        bag = self.case/'bag'
        bag.mkdir()
        shard = bag/'bag_0.db3'
        shard.touch()
        (bag/'metadata.yaml').write_text(json.dumps(dict(rosbag2_bagfile_information=dict(
            relative_file_paths=[shard.name],files=[dict(path=shard.name)],storage_identifier='sqlite3',
            compression_format=''))))
        self.assertEqual(storage.candidates(self.task,self.name,self.manifest),[trace,shard])
        (bag/'bag_0.db3-wal').touch()
        self.assertEqual(storage.candidates(self.task,self.name,self.manifest),[trace])
