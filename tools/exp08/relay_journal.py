"""EXP-08 single-producer relay journal. Only file I/O leaves the executor."""
from contextlib import contextmanager
import json
import os
from queue import SimpleQueue
from threading import Thread


REVISION = 'fifo-writer-v1'


class Journal:
    def __init__(self):
        self.lines = SimpleQueue()
        self.error = None
        self.rows = 0

    def write(self, line):
        # Even fault() records before publishing the fault and forcing zero.
        # Never raise the writer's error here or block that safety sequence.
        self.lines.put(line)

    def drain(self, stream):
        try:
            for line in iter(self.lines.get, None):
                stream.write(line)
                self.rows += 1
            stream.flush()
            os.fsync(stream.fileno())
        except Exception as exc:
            self.error = exc


@contextmanager
def relay_journal(path, session):
    journal = Journal()
    with path.open('x', buffering=1) as stream:
        writer = Thread(target=journal.drain, args=(stream,), name='relay-journal')
        writer.start()
        try:
            yield journal
        finally:
            journal.lines.put(None)
            writer.join()
            if journal.error is not None:
                raise journal.error
    with (path.parent/'exp08-relay-saved.json').open('x') as saved:
        json.dump(dict(journal_revision=REVISION, session_id=session,
                       run_id=path.parent.name, rows=journal.rows), saved)
