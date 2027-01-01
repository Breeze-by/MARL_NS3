"""Offline synthetic scan tests for the optional moving-object hold."""
import cmath
import math
from types import SimpleNamespace
import unittest

from nav.moving_guard import LASER, MovingGuard


def scan(center):
    # A 0.1 m radius cylinder at the given measured point in the lidar frame.
    increment = math.tau/450
    ranges=[]
    for i in range(450):
        p=center*cmath.exp(-1j*i*increment)
        value=math.inf
        if p.real>0 and abs(p.imag)<.10:
            value=p.real-math.sqrt(.01-p.imag*p.imag)
        ranges.append(value)
    return SimpleNamespace(range_min=.03,range_max=12.,angle_min=0.,
                           angle_increment=increment,ranges=ranges)


def sequence(points):
    g=MovingGuard()
    events=[]
    for tick,obj in enumerate(points):
        stamp=(tick+1)*100_000_000
        base=complex(.018*tick,0.)
        rot=cmath.exp(.045j*tick)
        g.pose=stamp+45_000_000,base,rot
        result=g.observe(scan((obj-base)/rot-LASER),stamp)
        if result:
            events.append(result)
    return events,g.until


class Movement(unittest.TestCase):
    def test_static_while_turning_and_translating(self):
        self.assertEqual(sequence([complex(.95,.25)]*18),([],0))

    def test_crossing(self):
        events,until=sequence([complex(.75,.6-.08*i) for i in range(8)])
        self.assertEqual(len(events),1)
        self.assertGreater(until,2_000_000_000)

    def test_receding_off_path(self):
        self.assertEqual(sequence([complex(.7,.55+.06*i) for i in range(8)]),([],0))

    def test_jump(self):
        self.assertEqual(sequence([.6+.1j,.61+.1j,1.15+.05j,1.16+.05j]),([],0))


if __name__=='__main__':
    unittest.main()
