"""Full F1+A2+C0 decision slots, in physical simulation nanoseconds."""
from tools.tb_t98.cadence import MOTION, NS


PERIODS_MS = range(100, 1001, 100)
BY_SECONDS = {ms / 1000: ms * 1_000_000 for ms in PERIODS_MS}


def period_ns(period_s):
    if type(period_s) not in (int, float) or period_s not in BY_SECONDS:
        raise ValueError('Expected a decision period of 100 to 1000 ms in steps of 100 ms')
    return BY_SECONDS[period_s]


def schedule_ns(period_s):
    period = period_ns(period_s)
    return range(20 * NS + period, 140 * NS, period)


def contract(base, period_s):
    slots = schedule_ns(period_s)
    if (base['autonomy_epoch_ns'] != 20 * NS or base['decision_permission_end_ns'] != slots.stop
            or base['timing_tolerance_ns'] != 10_000_000):
        raise ValueError('Unexpected Waffle decision window or physical quantum')
    return dict(base, id=f'light-G20-grid{slots.step // 1_000_000}ms-end140-v1',
                first_decision_ns=slots.start, decision_period_ns=slots.step,
                end=base['end'].replace('[25,140)', f'[{slots.start / NS:g},140)'))


def motion_period_ns(config):
    if config['motion_revision'] != MOTION:
        raise ValueError('Unexpected Waffle motion revision')
    return period_ns(config['decision_period_s'])


def settings(ms):
    if type(ms) is not int or ms not in PERIODS_MS:
        raise ValueError('Invalid Waffle period in ms')
    slots = schedule_ns(ms / 1000)
    return dict(id='light-full-allocation-v1', period_ms=ms, period_ns=slots.step,
                goal_ttl_ns=slots.step, scheduled_attempts=len(slots),
                episode_decisions=max(130, len(slots)))
