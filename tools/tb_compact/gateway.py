"""Encode at submission, restore only after native ns-3 TCP receipt."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

if __name__=='__main__':
    sys.path.insert(1,str(Path(__file__).resolve().parents[2]))

from tools.tb_hold import hold_gateway
from tools.tb_t98.protocol import HEADER
from tools.tb_wifi import transport
from tools.tb_compact import codec


PROFILE = dict(id='mr3-grid-zlib-v1',level=codec.LEVEL,marker_hex=codec.MARK.hex(),
               flows=sorted(codec.FLOWS),header_bytes=HEADER.size,policy='only_if_smaller')


class CompactRadio(transport.Radio):
    def submit(self,packet,row):
        if row['flow'] in codec.FLOWS:
            raw = bytes(packet)
            packet = codec.encode(raw)
            row.update(logical_mr3_bytes=len(raw),logical_tx_mr3_sha256=sha256(raw).hexdigest(),
                       compressed=len(packet)<len(raw))
        # The original sender hashes the actual bytes offered to the worker.
        super().submit(packet,row)

    def complete(self,packet,rx_ns):
        flow,seq = HEADER.unpack_from(packet)[6:8]
        row = self.in_flight.get(seq)
        # Preserve the original route, length, ordering and on-wire digest checks.
        super().complete(packet,rx_ns)
        if flow not in codec.FLOWS:
            return
        meta,_,rpc = self.arrivals.pop(seq)
        raw = codec.decode(packet)
        digest = sha256(raw).hexdigest()
        if len(raw)!=row['logical_mr3_bytes'] or digest!=row['logical_tx_mr3_sha256']:
            raise ValueError(f'MR3 decode mismatch at {seq}')
        body = raw[HEADER.size:]
        row.update(logical_rx_mr3_sha256=digest,wire_body_sha256=row['rx_cdr_sha256'],
                   rx_cdr_sha256=sha256(body).hexdigest())
        # bytes carries the legacy destination envelope size. tcp_bytes
        # remains the actual size on the socket, including the MR3 header.
        meta['bytes'] = len(body)+8
        self.arrivals[seq] = meta,body,rpc


if __name__=='__main__':
    ready = json.loads(Path(os.environ['EXP02_READY']).read_bytes())
    if ready.get('tb_compact')!=PROFILE or ready.get('map_delay_ns') is not None:
        raise ValueError('Expected an isolated lossless MR3 order')
    with patch.object(transport,'Radio',CompactRadio):
        raise SystemExit(hold_gateway.main())
