"""Retire only the allocation barrier after an observed T98 dispatch stop."""
import json
import signal
import time


def retire(controller):
    state = controller.state
    if (state.failure or state.mode not in ('RUN', 'STOP_COUPLED') or state.inflight
            or state.attempt_barrier_pending is not None):
        return
    case = controller.output.parent.with_suffix('')  # <case>.time-control
    try:
        request = json.loads((case/'t98-stop-request.json').read_text())
        spin = json.loads((case/'controller/graceful-spin.json').read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return  # The files may still be in progress. The original timeout applies.

    barrier = state.attempt_barrier
    signals = spin['signal_requests']
    if (request['session_id'] != barrier['session_id'] or request['pid'] != spin['pid']
            or request['bound_ns'] > barrier['next_slot_ns'] or state.physical_ns != barrier['next_slot_ns']
            or not spin['stop_requested'] or not spin.get('context_ok_at_boundary')
            or 'exception_type' in spin or not signals or signals[0]['signal'] != signal.SIGINT):
        return
    now = time.monotonic_ns()
    if not (request['requested_ns'] <= signals[0]['handler_monotonic_ns']
            <= spin['spin_boundary_exit_monotonic_ns'] <= spin['spin_adapter_finished_monotonic_ns'] <= now):
        return
    if state.check_progress(now):
        return  # A late proof cannot clear a timeout.
    proof = dict(request, signal_ns=signals[0]['handler_monotonic_ns'],
                 spin_finished_ns=spin['spin_adapter_finished_monotonic_ns'],
                 slot_ns=state.physical_ns, wait_since_ns=state.attempt_barrier_wait_ns)
    controller.retired_barrier = dict(barrier, retired=proof)
    state.attempt_barrier = None
    state.attempt_barrier_wait_ns = None
    controller.record('exp08_attempt_barrier_retired', proof)
