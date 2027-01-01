"""Fault boundaries in local simulated time. Run python3 -m unittest nav.guard_test."""
import unittest
from nav.guard import Gate, LIMIT

RUN = (.2, 0., 0.)


class TestGate(unittest.TestCase):
    def setUp(self):
        self.g = Gate()
        for key in LIMIT:
            if key != 'control':
                self.g.update(key, 0, 0)

    def test_unready(self):
        self.assertFalse(Gate().command(0, RUN))
        self.assertFalse(self.g.command(LIMIT['scan'], RUN))

    def test_idle(self):
        self.assertTrue(self.g.command(0, RUN))
        self.assertFalse(self.g.command(1, (0., 0., 0.)))
        self.g.update('odom', 100_000_000, 100_000_000)
        self.assertTrue(self.g.command(160_000_000, RUN))

    def test_stale_or_future(self):
        for stamp in [0, 600_000_000]:
            self.g.update('heartbeat', 500_000_000, stamp)
            self.assertNotIn('heartbeat', self.g.last)

    def test_late_callback(self):
        self.assertTrue(self.g.command(0, RUN))
        self.g.update('odom', LIMIT['odom'], LIMIT['odom'])
        self.assertEqual('odom', self.g.fault)

    def test_invalid(self):
        self.assertTrue(self.g.command(0, RUN))
        self.assertFalse(self.g.command(1, (float('nan'), 0., 0.)))
        self.assertEqual('control', self.g.fault)

    def test_jumps(self):
        self.assertTrue(self.g.command(0, RUN))
        self.g.check(-1)
        self.assertIsNotNone(self.g.fault)

    def test_dropout_restore(self):
        for key, age in LIMIT.items():
            with self.subTest(key=key):
                self.setUp()
                self.assertTrue(self.g.command(0, RUN))
                for t in range(10_000_000, age + 1, 10_000_000):
                    for sensor in LIMIT:
                        if sensor not in (key, 'control'):
                            self.g.update(sensor, t, t)
                    if key != 'control':
                        self.g.command(t, RUN)
                    self.g.check(t)
                self.assertEqual((key, age), (self.g.fault, self.g.when))
                for sensor in LIMIT:
                    if sensor != 'control':
                        self.g.update(sensor, t, t)
                self.assertFalse(self.g.command(t, RUN))
