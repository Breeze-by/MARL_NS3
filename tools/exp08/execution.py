"""Physical lease transitions shared by fixed passages and live exploration."""
from tools.exp03.resource_leasing import CLEAR_SAMPLES, MAX_CLEAR_GAP_S


def may_grant(*, owner, occupants, held_by=None, continuation=False):
    """An existing lease can only be extended by its owner, never reacquired."""
    return (bool(owner) and (held_by == owner if continuation else held_by is None)
            and not (set(occupants) - {owner}))


def action_closed(*, accepted, uuid, raw_status, terminal, result_ack, handle_free, idle):
    """Take the accepted and acknowledged UUIDs from the session/token-checked events."""
    return bool(uuid and accepted == uuid == result_ack and raw_status in (4, 5, 6)
                and terminal == {4:'succeeded', 5:'canceled', 6:'aborted'}[raw_status]
                and handle_free and idle)


def advance_clear(clear, sample, *, entered_g, terminal_g, direction_ok=True):
    """Accumulate distinct post-terminal receipts. A stale source passes None."""
    if (sample is None or entered_g is None or terminal_g is None or not direction_ok
            or sample['odom_g'] <= max(entered_g, terminal_g) or sample['occupied_by']
            or sample['footprint_gap_m'] <= 0):
        clear.clear()
        return False
    if clear:
        prev = clear[-1]
        if sample['peer_sequence'] <= prev['peer_sequence'] or sample['odom_g'] <= prev['odom_g']:
            return False
        if (sample['peer_sequence'] != prev['peer_sequence'] + 1
                or sample['odom_g'] - prev['odom_g'] > MAX_CLEAR_GAP_S):
            clear.clear()
    clear.append(sample)
    return len(clear) == CLEAR_SAMPLES


def may_clear_once(*, closed, idle, handle_free, stationary, owner, occupants, attempted, fresh):
    """Permit one continuation on the existing lease only after registry closure."""
    return bool(closed and idle and handle_free and stationary and not attempted and fresh
                and owner and tuple(occupants) == (owner,))
