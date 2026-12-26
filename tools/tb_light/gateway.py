"""Instrument the same CompactRadio for both profiles of the uplink study."""
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(1,str(Path(__file__).resolve().parents[2]))
from tools.tb_compact.gateway import CompactRadio, PROFILE
from tools.tb_hold import hold_gateway
from tools.tb_light import timing,uplink
from tools.tb_wifi import transport


if __name__=='__main__':
    ready = json.loads(Path(os.environ['EXP02_READY']).read_bytes())
    if (ready.get('tb_compact')!=PROFILE or ready.get('map_delay_ns') is not None
            or ready['tb_light']!=uplink.contract(ready['tb_light']['profile'])):
        raise ValueError('Expected a timed compact or light order')
    with patch.object(transport,'Radio',timing.timed_radio(CompactRadio)):
        raise SystemExit(hold_gateway.main())
