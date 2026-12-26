"""Per-message zlib for MR3 map CDRs and bound mask envelopes only.

Map CDR encapsulation begins with 00. A mask begins with a big-endian
metadata length below the MR3 body limit, also starting with 00. Reserve
FF for compressed data on these flows. No additional bytes on raw frames.
"""
from struct import pack
import zlib

from tools.tb_t98.protocol import HEADER,MAX_BODY

FLOWS = frozenset((21,41,61,25,45,65,30,50,70,33,53,73))
MARK = b'\xff'
LEVEL = 1


def _target(packet):
    fields = HEADER.unpack_from(packet)
    if not 0<fields[-1]<=MAX_BODY or len(packet)!=HEADER.size+fields[-1]:
        raise ValueError('Invalid MR3 payload length')
    return fields[6] in FLOWS


def _replace(packet,body):
    return packet[:HEADER.size-4]+pack('!I',len(body))+body


def encode(packet):
    if not _target(packet):
        return packet
    body = packet[HEADER.size:]
    if body.startswith(MARK):
        raise ValueError('Raw MR3 grid uses the reserved compression marker')
    compact = MARK+zlib.compress(body,LEVEL)
    return _replace(packet,compact) if len(compact)<len(body) else packet


def decode(packet):
    if not _target(packet) or not packet.startswith(MARK,HEADER.size):
        return packet
    stream = zlib.decompressobj()
    try:
        body = stream.decompress(packet[HEADER.size+1:],MAX_BODY+1)
    except zlib.error as error:
        raise ValueError('Invalid MR3 compressed payload') from error
    if not stream.eof or stream.unused_data or not 0<len(body)<=MAX_BODY or body.startswith(MARK):
        raise ValueError('Invalid MR3 compressed stream boundary or decoded size')
    return _replace(packet,body)
