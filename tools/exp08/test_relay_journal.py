import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from tools.exp08.relay_journal import Journal, relay_journal


class RelayJournalTest(unittest.TestCase):
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.log = Path(root.name)/'exp08-relay.jsonl'
        self.saved = self.log.parent/'exp08-relay-saved.json'

    def test_slow_writer_drains_in_capture_order(self):
        busy, release = Event(), Event()
        original = Journal.drain

        def stalled(journal, stream):
            busy.set()
            if not release.wait(3):
                journal.error = TimeoutError()
                return
            original(journal, stream)

        lines = [json.dumps(dict(kind=kind, mono_ns=at))+'\n' for at, kind in
                 enumerate(('relay_start', 'motion', 'drive', 'driver_zero_consumed', 'relay_end'))]
        with patch.object(Journal, 'drain', stalled), relay_journal(self.log, 22) as journal:
            self.assertTrue(busy.wait(1))
            for line in lines:
                journal.write(line)
            self.assertEqual(self.log.read_text(), '')
            self.assertFalse(self.saved.exists())
            release.set()
        self.assertEqual(self.log.read_text(), ''.join(lines))
        self.assertEqual(json.loads(self.saved.read_text()), dict(
            journal_revision='fifo-writer-v1', session_id=22, run_id=self.log.parent.name, rows=5))

    def test_failure_does_not_interrupt_fault_and_zero(self):
        failed = Event()
        original = Journal.drain

        def fail_write(journal, stream):
            with patch.object(stream, 'write', side_effect=OSError('no space')):
                original(journal, stream)
            failed.set()

        with patch.object(Journal, 'drain', fail_write):
            with self.assertRaisesRegex(OSError, 'no space'):
                with relay_journal(self.log, 22) as journal:
                    journal.write('motion\n')
                    self.assertTrue(failed.wait(1))
                    self.assertIsInstance(journal.error, OSError)
                    journal.write('fault\n')
                    journal.write('zero\n')
                    journal.write('relay_end\n')
        self.assertFalse(self.saved.exists())

    def test_abort_has_no_success_receipt(self):
        with self.assertRaisesRegex(RuntimeError, 'aborted'):
            with relay_journal(self.log, 22) as journal:
                journal.write('start\n')
                raise RuntimeError('aborted')
        self.assertEqual(self.log.read_text(), 'start\n')
        self.assertFalse(self.saved.exists())
