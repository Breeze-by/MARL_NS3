"""Motion permission for one isolated robot. Callers serialize updates and publication."""
from time import monotonic_ns, time_ns
from .cadence import MOTION as REVISION


START_NS = 20_000_000_000
END_NS = 140_000_000_000
CLOCK_TIMEOUT_NS = 2_000_000_000  # Existing time-control wall deadline.
MASK_MAX_AGE_NS = 600_000_000
CLOCK_QUANTUM_NS = 10_000_000


def motion_period_ns(config):
    if 'motion_revision' not in config:
        return None  # Archived D0 orders.
    if (config['motion_revision'] != REVISION or type(config['decision_period_s']) is not int
            or config['decision_period_s'] not in (2, 5)):
        raise ValueError('Unexpected Waffle motion or decision period')
    return config['decision_period_s'] * 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class MotionPermission:
    """An accepted UUID persists across KEEP. Silence never creates a new UUID."""

    def __init__(self, period_ns, stop, latch):
        self.period_ns = period_ns
        self.stop, self.latch = stop, latch
        self.now = self.mask = self.clock_wall = None
        self.owner = self.accepted_wall = None
        self.last_goal = -1
        self.closed = set()
        self.halted = False
        self.report = dict(revision=REVISION, fault=None, events=[], forwarded=0, blocked=0)

    def record(self, kind, **fields):
        self.report['events'].append(dict(kind=kind, sim_ns=self.now, uuid=self.owner, **fields))

    def halt(self, fault=None):
        if self.halted:
            return
        self.halted = True
        self.report['fault'] = fault
        self.record('halt', reason=fault)
        self.cancel()
        if fault:
            self.latch()

    def clock(self, stamp):
        if self.now is not None and stamp < self.now:
            self.halt('robot_clock_rollback')
        if self.now != stamp:
            self.check()  # A late clock must not erase an outage.
            self.now, self.clock_wall = stamp, monotonic_ns()
            self.check()

    def mask_received(self, stamp):
        self.check()  # Test the preceding interval before refreshing.
        if self.mask is None or stamp > self.mask:
            self.mask = stamp

    def check(self):
        if self.halted:
            return False
        if self.now is None or self.now < START_NS:
            return False
        if self.now >= END_NS:
            self.halt()
            return False
        if monotonic_ns() - self.clock_wall > CLOCK_TIMEOUT_NS:
            self.halt('robot_clock_timeout')
        elif self.mask is None or self.now - self.mask > MASK_MAX_AGE_NS:
            self.halt('robot_mask_timeout')
        return not self.halted

    def request(self, uuid, stamp):
        if (not self.check() or self.owner is not None or uuid in self.closed
                or stamp <= self.last_goal or not START_NS <= stamp <= self.now + CLOCK_QUANTUM_NS
                or stamp >= END_NS
                or self.now - stamp >= self.period_ns):
            return False
        self.owner, self.last_goal = uuid, stamp
        self.record('pending', goal_ns=stamp)
        return True

    def response(self, uuid, accepted):
        if self.owner != uuid:
            return  # Canceled, completed or halted before the reply.
        if not accepted:
            self.cancel(uuid)
        elif self.check():
            if self.now - self.last_goal >= self.period_ns:
                self.halt('late_goal_acceptance')
            else:
                self.accepted_wall = time_ns()
                self.record('accepted', mask_ns=self.mask)

    def cancel(self, uuid=None):
        if uuid is not None:
            self.closed.add(uuid)
        if self.owner is not None and uuid in (None, self.owner):
            self.record('revoked')
            self.closed.add(self.owner)
            self.owner = self.accepted_wall = None
            self.stop()

    def permit(self, source_wall):
        # Twist has no goal UUID. Reject DDS samples queued before acceptance.
        ok = (self.check() and self.accepted_wall is not None
              and self.accepted_wall <= source_wall <= time_ns())
        self.report['forwarded' if ok else 'blocked'] += 1
        return ok
