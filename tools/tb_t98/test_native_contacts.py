"""The G20 admission requires a real packet from the current gzserver."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from .native_contacts import BACKEND, require_ready


class NativeContactReadiness(unittest.TestCase):
    def test_startup_is_tied_to_session_world_pid_and_first_physics_sample(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'fixture.native.jsonl'
            start = dict(kind='native_waiting', backend=BACKEND, pid=123, world='fixture',
                         session_id=42, arrival_monotonic_ns=20,
                         stamp_trace_format='sim_ns_lines_v1', stamp_trace_file=path.name+'.stamps')
            first = dict(kind='native_ready', arrival_monotonic_ns=21, packets=1,
                         first_sim_ns=1000000, last_sim_ns=1000000, serialization_errors=0)
            line = json.dumps(start)+'\n'
            path.write_text(line)
            with self.assertRaises(ValueError):
                require_ready(path, 'fixture', 42, 123)
            for change in (dict(kind='native_topic_advertised'), dict(packets=0), dict(serialization_errors=1)):
                path.write_text(line+json.dumps(dict(first, **change))+'\n')
                with self.assertRaises(ValueError):
                    require_ready(path, 'fixture', 42, 123)
            # The rest of the evidence is still being recorded and must not
            # be parsed as part of live admission.
            path.write_text(line+json.dumps(first)+'\n{"kind":')
            self.assertEqual(require_ready(path, 'fixture', 42, 123), start)
            for identity in (('other', 42, 123), ('fixture', 43, 123), ('fixture', 42, 999)):
                with self.assertRaises(ValueError):
                    require_ready(path, *identity)
