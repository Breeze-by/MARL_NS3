"""Exercise the real compressor and comparison on disposable run files."""
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import run_archive as archive


class ArchiveTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=archive.REPO/'local-runs')
        self.addCleanup(tmp.cleanup)
        self.task = Path(tmp.name)
        self.case = self.task/'trial'
        self.case.mkdir()
        self.path = self.case/'large.json'
        self.payload = bytes(range(256))*1024
        self.path.write_bytes(self.payload)
        self.packed = self.case/'large.json.zst'

    def test_journal_directory_and_non_overwriting_restore(self):
        files = [self.path, self.task/'observe/trial.jsonl', self.task/'trial.network/native/ledger.jsonl']
        for p in files[1:]:
            p.parent.mkdir(parents=True)
            p.write_bytes(self.payload)
        self.path.chmod(0o640)
        stamp = self.path.stat().st_mtime_ns
        journal = self.task/'archive.jsonl'
        stats = archive.archive_files(files, journal)
        self.assertEqual(stats['counts'], {'archived': 3})
        self.assertLess(stats['after_bytes'], stats['before_bytes'])
        self.assertFalse(any(p.exists() for p in files))
        self.assertEqual(set(archive.restore_paths(journal)), set(archive.restore_paths(self.case)))
        for path in archive.restore_paths(self.case):
            self.assertEqual(archive.restore_file(path)['status'], 'restored')
            self.assertTrue(path.is_file())
        for p in files:
            self.assertEqual(p.read_bytes(), self.payload)
        self.assertEqual(self.path.stat().st_mtime_ns, stamp)
        self.assertEqual(self.path.stat().st_mode & 0o777, 0o640)
        self.path.write_bytes(b'preserve')
        self.assertEqual(archive.restore_file(self.packed)['status'], 'exists')
        self.assertEqual(archive.archive_file(self.path)['status'], 'exists')
        self.assertEqual(self.path.read_bytes(), b'preserve')

    def test_bad_comparison_full_disk_and_concurrent_edit_keep_original(self):
        journal = self.task/'archive.jsonl'
        for error in [RuntimeError('comparison'), OSError(28, 'no space')]:
            with patch.object(archive, '_verify', side_effect=error), self.assertRaises(type(error)):
                archive.archive_files([self.path], journal)
            self.assertEqual(self.path.read_bytes(), self.payload)
            self.assertFalse(self.packed.exists())
        self.assertEqual([json.loads(x)['status'] for x in journal.read_text().splitlines()], ['error']*2)
        with patch.object(archive, '_verify', side_effect=lambda *_:self.path.write_bytes(b'edited')):
            with self.assertRaisesRegex(RuntimeError, 'changed'):
                archive.archive_file(self.path)
        self.assertEqual(self.path.read_bytes(), b'edited')
        self.assertEqual(list(self.case.iterdir()), [self.path])

    def test_corrupt_archive_is_not_published_as_restored(self):
        archive.archive_file(self.path)
        self.packed.write_bytes(self.packed.read_bytes()[:-5])
        with self.assertRaises(subprocess.CalledProcessError):
            archive.restore_file(self.packed)
        self.assertEqual(list(self.case.iterdir()), [self.packed])

    def test_links_open_files_and_database_sidecars(self):
        link = self.task/'link'
        link.symlink_to(self.case)
        with self.assertRaises(ValueError):
            archive.archive_file(link/self.path.name)
        with self.path.open('rb'), self.assertRaises(ValueError):
            archive.archive_file(self.path)
        os.link(self.path, self.task/'hardlink')
        with self.assertRaises(ValueError):
            archive.archive_file(self.path)
        db = self.case/'bag_0.db3'
        db.write_bytes(self.payload)
        (self.case/'bag_0.db3-wal').touch()
        with self.assertRaisesRegex(RuntimeError, 'sidecar'):
            archive.archive_file(db)
        self.assertTrue(db.exists())

    def test_recovery_includes_sibling_network_without_following_links(self):
        network = self.task/'trial.network'
        native = network/'native'
        native.mkdir(parents=True)
        expected = {network/'hub-ingress.json.zst', network/'hub-deliveries.json.zst',
                    native/'packet-ledger.jsonl.zst'}
        for file in expected:
            file.touch()
        external = self.task/'elsewhere'
        external.mkdir()
        (external/'trial.jsonl.zst').touch()
        (self.case/'outside').symlink_to(external)
        (self.task/'observe').symlink_to(external)
        (network/'linked.zst').symlink_to(external/'trial.jsonl.zst')
        self.assertEqual(set(archive.restore_paths(self.case)), expected)
        network.rename(self.task/'saved')
        network.symlink_to(external)
        self.assertEqual(list(archive.restore_paths(self.case)), [])
