"""Keep logical ROS/CDR evidence separate from the compact MR3 bytes."""
from unittest.mock import patch

from tools.tb_comm import limits
from tools.tb_t98.protocol import HEADER
from tools.tb_wifi.audit import START, install as wifi_install, timing as wifi_timing
from tools.tb_wifi.evidence import application as wifi_application
from . import codec
from .gateway import PROFILE


def install(mode,seed,*,separate_flows=()):
    from tools.tb_t98 import gateway_audit as gateway
    original = limits.with_limits

    def bind(function,edits):
        # Apply at the same source binding as the existing Wi-Fi substitutions.
        if function is gateway.check_fifo:
            edits = [*edits,("frame['tcp_bytes'] != HEADER.size + frame['bytes']",
                             "frame.get('logical_mr3_bytes',frame['tcp_bytes']) != HEADER.size + frame['bytes']")]
        elif function is gateway.check_gateway:
            edits = [*edits,("counts, sizes, requests = check_fifo(gateway,queue,session)",
                """counts, sizes, requests = check_fifo(gateway,queue,session)
    wire = Counter()
    for item in queue['frames']:
        wire[item['flow']] += item['tcp_bytes']"""),
                ('mr3_bytes_by_flow={f:sizes[f]',
                 """mr3_bytes_by_flow=wire,wire_payload_bytes_by_flow={f:wire[f]-HEADER.size*n for f,n in counts.items()},
        logical_mr3_bytes_by_flow={f:sizes[f]"""),
                ("'Whole-run FIFO admissions", "'payload_bytes_by_flow is decoded; mr3_bytes_by_flow is on wire. Whole-run FIFO admissions")]
        return original(function,edits)

    with patch.object(limits,'with_limits',bind):
        wifi_install(mode,seed,separate_flows=separate_flows)


def verify_frames(frames,end_ns):
    raw = wire = total = checked = packed = 0
    for f in frames:
        logical = HEADER.size + f['bytes']
        size = f['tcp_bytes']
        target = f['flow'] in codec.FLOWS
        if target:
            if (logical!=f['logical_mr3_bytes'] or f['logical_tx_mr3_sha256']!=f['logical_rx_mr3_sha256']
                    or not HEADER.size<size<=logical or f['compressed']!=(size<logical)
                    or not f['compressed'] and (f['logical_tx_mr3_sha256']!=f['tx_mr3_sha256']
                                                or f['wire_body_sha256']!=f['rx_cdr_sha256'])):
                raise ValueError(f"Invalid compact frame {f['sequence']}")
        elif size!=logical or 'compressed' in f:
            raise ValueError(f"Non-grid MR3 changed at {f['sequence']}")
        if f['tcp_channel'] and START<=f['wifi_admit_ns']<end_ns:
            raw += logical
            wire += size
            total += 1
            checked += target
            packed += size<logical
    return dict(profile=PROFILE,business_frames=total,checked_frames=checked,compressed_frames=packed,
                raw_mr3_bytes=raw,wire_mr3_bytes=wire,
                scope='Business admissions [G20,end), all MR3 headers included. TCP/IP and radio overhead excluded.')


def timing(directory,frames,end_ns,native):
    result = wifi_timing(directory,frames,end_ns,native)
    result['compact'] = verify_frames(frames,end_ns)
    return result


def application(directory,frames,audit,summary):
    # PCAP contains wire bytes. A fallback navigation sample may itself be
    # compressed. Use its on-wire body length and digest for the PCAP join.
    wire = [dict(f,bytes=f['tcp_bytes']-HEADER.size,rx_cdr_sha256=f['wire_body_sha256'])
            if f.get('compressed') else f for f in frames]
    result = wifi_application(directory,wire,audit,summary)
    if 'frame' in result:
        f = frames[result['frame']['id']-1]
        result.update(wire_body_sha256=result['cdr_sha256'],cdr_sha256=f['rx_cdr_sha256'])
    return result
