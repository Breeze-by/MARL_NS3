"""Isolated two-AP Gazebo study. Compare --arm dual with --arm roam."""
import argparse
import sys
from unittest.mock import patch

from tools.tb_hold import __main__ as hold
from . import audit, build, study


def main():
    if sys.argv[1:2]!=['--evaluate']:
        cli = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
            usage='%(prog)s --task NAME --arm MODE {plan --case ID SEED SESSION,run,archive ID}')
        cli.add_argument('--arm',choices=tuple(audit.PROFILES),required=True)
        cli.parse_known_args()
    study.install()
    mount,invoke = hold.overlay,hold.wifi.base.invoke
    sources = [build.HERE/name for name in ('__main__.py','study.py','audit.py','build.py',
                                            'gateway.py','dual-ap.patch')]
    sources.extend([build.BUILD/'wifi-link.cc',build.BUILD/'build.sh'])

    def overlay(task,runner,mode):
        mount(task,runner,mode)
        # The Wi-Fi overlay replaces this import after the hold overlay.
        site = '        from tools.tb_comm.wire import install'
        hold.update(runner,[(site,'''        from tools.tb_roam import study
        study.install()
'''+site),('/mnt/tools/tb_hold/hold_gateway.py','/mnt/tools/tb_roam/gateway.py')])

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m','tools.tb_hold','--evaluate']:
            cmd[3] = 'tools.tb_roam'
        return invoke(cmd,log)

    with (patch.multiple(hold,overlay=overlay,SOURCES=[*hold.SOURCES,*sources]),
          patch.object(hold.wifi.base,'invoke',invoke_audit),
          patch.object(hold.wifi.audit,'verify',study.verify)):
        hold.main()


if __name__=='__main__':
    main()
