"""Waffle Light baseline with the same control clock, F1 implementation and DDS as ROSOrin."""
import shutil
from unittest.mock import patch

import team


def overlay(task, period):
    runner, shims = team.shared_overlay(task, period, False)
    shutil.copy2(__file__, task/'rosorin/waffle.py')
    shim = task/'shim/bwrap'
    anchor = "            shim = '/mnt/'"
    shim.write_text(team.replace_once(shim.read_text(), anchor, """
            argv[pos:pos] = ['--ro-bind', str(Path(__file__).resolve().parents[1]/'rosorin'), '/media']
""" + anchor))
    return runner, shims


if __name__ == '__main__':
    with (team.native_order.bindings(mecanum=False),
          patch.object(team.light.hold, 'overlay', team.hq_overlay),
          patch.multiple(team.baseline, overlay=overlay, task_sources=team.sources, execute=team.execute)):
        team.light.main()
