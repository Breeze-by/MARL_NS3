"""Isolated hold-policy Wi-Fi run with lossless grid and mask compression."""
import argparse
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_hold import __main__ as hold
from tools.tb_wifi import evidence
from . import audit
from .gateway import PROFILE


HERE = Path(__file__).resolve().parent
SOURCES = [HERE/name for name in ('__main__.py','gateway.py','audit.py','codec.py')]
MODES = ('good','load:240')


def main():
    if sys.argv[1:2]==['--evaluate']:
        if sys.argv[2] not in MODES:
            raise ValueError('Unregistered compact Wi-Fi arm')
    else:
        cli = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
            usage='%(prog)s --task NAME --arm MODE {plan --case ID SEED SESSION,run,archive ID}')
        cli.add_argument('--arm',choices=MODES,required=True)
        cli.parse_known_args()
        if any(a.split('=')[0]=='--map-delay-s' for a in sys.argv):
            cli.error('Map delay is not part of this order')
    study = hold.stable.study
    schedule,seal,check = study.managed.schedule,study.baseline.seal_gateway,study.check
    mount,invoke = hold.overlay,hold.wifi.base.invoke

    def scheduled(*args,**kw):
        return dict(schedule(*args,**kw),tb_compact=PROFILE)

    def sealed(task,order,save,period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['tb_compact'] = PROFILE
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose']+', MR3 per-frame lossless grid and mask compression')

    def checked(task,slot,ready,arm):
        if ready.get('tb_compact')!=PROFILE or hold.wifi.read(task/'plan.json').get('tb_compact')!=PROFILE:
            raise ValueError('Wrong compact protocol or order')
        return check(task,slot,ready,arm)

    def overlay(task,runner,mode):
        mount(task,runner,mode)
        hold.update(runner,[('/mnt/tools/tb_hold/hold_gateway.py','/mnt/tools/tb_compact/gateway.py')])

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m','tools.tb_hold','--evaluate']:
            cmd[3] = 'tools.tb_compact'
        return invoke(cmd,log)

    with (patch.multiple(hold,overlay=overlay,SOURCES=[*hold.SOURCES,*SOURCES]),
          patch.multiple(study,check=checked),
          patch.object(study.managed,'schedule',scheduled),
          patch.object(study.baseline,'seal_gateway',sealed),
          patch.object(hold.wifi.base,'invoke',invoke_audit),
          patch.multiple(hold.wifi.audit,install=audit.install,timing=audit.timing),
          patch.object(evidence,'application',audit.application)):
        hold.main()


if __name__=='__main__':
    main()
