"""Run historical communication entry points on the isolated ROSOrin platform.

From rosorin_sim_ws, use python3 -B -m study.transports tb_hold --arm burst
--task NAME plan --case x1f1a2 1391281982 SESSION --reuse-build tbd2001.
Keep the same entry, task and arm for run and archive.
"""
import importlib
import sys
from unittest.mock import patch

import team
from tools.tb_delay import __main__ as delay
from tools.tb_wifi import audit, radio

ENTRIES = ('tb_wifi', 'tb_hold', 'tb_roam', 'tb_delay', 'tb_comm', 'tb_stable', 'tb_compact')


def launch(entry, argv):
    """Forward native arguments without changing the historical timing or audit."""
    if entry not in ENTRIES:
        raise ValueError(f'Expected one of {ENTRIES}')
    module = importlib.import_module(f'tools.{entry}.__main__')
    # tb_delay captured the original overlay at import. Burst and roaming
    # replace process-global Wi-Fi defaults, so restore them after the order.
    with (team.platform(),
          patch.object(delay, 'released_overlay', team.baseline.overlay),
          patch.multiple(radio, ONLINE_VARIANTS=radio.ONLINE_VARIANTS.copy(),
                         ONLINE_MODES=radio.ONLINE_MODES, ONLINE_EXE=radio.ONLINE_EXE),
          patch.object(audit, 'verify', audit.verify),
          patch.object(sys, 'argv', [entry, *argv])):
        return module.main()


if __name__ == '__main__':
    if len(sys.argv) < 2 or sys.argv[1] not in ENTRIES:
        raise SystemExit('Usage: python3 -m study.transports {' + ','.join(ENTRIES) + '} [native options]')
    launch(sys.argv[1], sys.argv[2:])
