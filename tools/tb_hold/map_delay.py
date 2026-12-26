"""Isolate uplink SLAM map latency after ordered ns-3 delivery, before C91 publication."""
from collections import Counter

from tools.tb_comm.wire import START_NS, distribution
from tools.tb_wifi.evidence import MAPS


def wait(row,sim,phase,*,delay_ns):
    if row['flow'] not in MAPS or row['capture_sim_ns']<START_NS:
        return False
    if 'map_ready_sim_ns' not in row:
        row.update(map_ready_sim_ns=sim,map_due_sim_ns=sim+delay_ns)
    # R92 freezes at shutdown. Only the explicit, post-exploration gateway
    # drain may flush remaining complete frames ahead of their deadlines.
    return phase!='closing_drain' and sim<row['map_due_sim_ns']


def verify(frames,end_ns,delay_ns):
    last = Counter()
    added,delays = [],[]
    cross_end = flushed = 0
    for row in frames:
        flow,channel = row['flow'],row['tcp_channel']
        capture,release = row['capture_sim_ns'],row['release_sim_ns']
        ready = release
        if flow in MAPS and capture>=START_NS:
            ready,due = row['map_ready_sim_ns'],row['map_due_sim_ns']
            closing = row['release_phase']=='closing_drain'
            if (due!=ready+delay_ns or ready>release or not closing and ready<row['wifi_step_ns']
                    or closing and release<end_ns or not closing and release<due):
                raise ValueError(f"Incorrect map wait at frame {row['sequence']}")
            flushed += release<due
            if release<end_ns:
                added.append(release-ready)
                delays.append(release-capture)
            elif capture<end_ns:
                cross_end += 1
        elif 'map_ready_sim_ns' in row or 'map_due_sim_ns' in row:
            raise ValueError('Unexpected wait outside the map treatment')
        # Reconstruct the original FIFO before the separate map wait.
        if ready<last[channel]:
            raise ValueError(f'Out-of-order Wi-Fi readiness on channel {channel}')
        last[channel] = ready
    return dict(map_delay_ns=delay_ns,in_window=len(added),cross_end=cross_end,
                flushed_early_after_stop=flushed,added_s=distribution(added),delay_s=distribution(delays))
