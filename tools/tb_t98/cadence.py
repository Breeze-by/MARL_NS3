"""Task-scoped allocation schedule over the unchanged D0 clock and physics."""
NS = 1_000_000_000
MOTION = 'waffle-safe-v1'
HQ_REVISION = 'waffle-hq-v2'
STATIC_TF = 'robot-relay-v1'


def contract(base, period_s):
    if type(period_s) is not int or period_s not in (2, 5):
        raise ValueError('Expected a 2 or 5 simulation second decision period')
    if period_s == 5:
        return base
    return dict(base, id='waffle-G20-attempt-G22-grid2-end140-v1',
                first_decision_ns=base['autonomy_epoch_ns'] + period_s * NS,
                decision_period_ns=period_s * NS,
                end=base['end'].replace('[25,140)', '[22,140)'))


def schedule_ns(period_s):
    return range((20 + period_s) * NS, 140 * NS, period_s * NS)
