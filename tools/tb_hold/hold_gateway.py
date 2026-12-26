"""Install the remote age policy only in a simulation order sealed for it."""
import json
from functools import partial
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(1,str(Path(__file__).resolve().parents[2]))
from tools.tb_comm import limits, wire
from tools.tb_hold import robot


def main():
    ready = json.loads(Path(os.environ['EXP02_READY']).read_bytes())
    if ready.get('tb_hold')!=robot.STUDY or not ready.get('authorized_gz01_execution'):
        raise ValueError('Expected isolated Gazebo hold study')
    original = limits.install_gateway

    def install():
        original()
        robot.install_gateway()

    with patch.object(limits,'install_gateway',install):
        if 'tb_wifi' not in ready:
            return wire.main()
        from tools.tb_wifi import transport
        if ready['tb_wifi']['mode']=='burst':
            from tools.tb_hold import burst
            burst.install()
        if ready.get('map_delay_ns') is not None:
            from tools.tb_hold import map_delay
            wait = partial(map_delay.wait,delay_ns=ready['map_delay_ns'])
            release = partial(transport.release_channels,defer=wait)
            with patch.object(transport,'release_channels',release):
                return transport.main()
        return transport.main()


if __name__=='__main__':
    raise SystemExit(main())
