"""A single Waffle order carried by a native ns-3 TCP/Wi-Fi process."""
import argparse
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_stable import __main__ as stable
from tools.tb_t98.baseline import base, read, run
from . import audit, radio


HERE = Path(__file__).resolve().parent
SOURCES = [HERE/name for name in ('__main__.py','radio.py','transport.py','audit.py',
                                  'pcap.py','evidence.py','build.sh','wifi-link.cc')]


def sources():
    return [*SOURCES,*radio.online_artifacts()]


def main():
    if sys.argv[1:2]==['--evaluate']:
        mode = sys.argv[2]
        argv = [sys.argv[0],'--evaluate','d0',sys.argv[3]]
    else:
        parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
            usage='%(prog)s --task NAME --arm {good,poor,weak} '
                  '{plan --case ID SEED SESSION [--reuse-build tbd2001],run [--keep-raw],archive ID}')
        parser.add_argument('--arm',choices=radio.MODES,required=True)
        args,rest = parser.parse_known_args()
        mode = args.arm
        argv = [sys.argv[0],'--arm','d0',*rest]

    # Retain the sealed zero-hold scheduler and original control hub. The
    # additional worker, not the hub or a host TCP socket, carries MR3 bytes.
    study = stable.study
    schedule,seal = study.managed.schedule,study.baseline.seal_gateway
    mount,check,verify,invoke = study.limits.overlay,study.check,study.verify,base.invoke

    def scheduled(name,cases,period):
        config = radio.online_profile(mode,int(cases[0][1]),int(cases[0][2]))
        return dict(schedule(name,cases,period),tb_wifi=config)

    def sealed(task,order,save,period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['tb_wifi'] = read(task/'plan.json')['tb_wifi']
        ready['network']['business_backend'] = radio.BACKEND
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose']+f", ns-3.40 MR3 Wi-Fi {mode}, {ready['tb_wifi']['admission']} admission, independent clock/model hub")

    def mounted(task,runner,arm,seed):
        mount(task,runner,arm,seed)
        site = f'from tools.tb_comm.wire import install\n        install({arm!r}, {seed})'
        text = study.limits.replace_once(runner.read_text(),site,
                        f'from tools.tb_wifi.transport import install\n        install({mode!r})')
        runner.chmod(0o644)
        runner.write_text(text)
        runner.chmod(0o444)

    def checked(task,slot,ready,arm):
        original = check(task,slot,ready,arm)
        config = radio.online_profile(mode,slot['physics_seed'],slot['session'])
        if (arm!='d0' or read(task/'plan.json').get('tb_wifi')!=config or ready.get('tb_wifi')!=config
                or ready['network']['business_backend']!=radio.BACKEND):
            raise ValueError('Wi-Fi plan, backend or session mismatch')
        return original

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m','tools.tb_stable','--evaluate']:
            cmd[3],cmd[5] = 'tools.tb_wifi',mode
        return invoke(cmd,log)

    def verified(task,slot,arm,retry):
        config = radio.online_profile(mode,slot['physics_seed'],slot['session'])
        save = run.save
        def save_wifi(path,data):
            save(path,dict(data,tb_wifi=config))
        with patch.object(run,'save',save_wifi):
            verify(task,slot,arm,retry)
        if retry and read(task/'comm-audit'/f"{slot['identity']}.json").get('tb_wifi')!=config:
            raise ValueError('Missing verified Wi-Fi evidence for archive')

    with (patch.object(sys,'argv',argv),
          patch.multiple(study,SOURCES=[*study.SOURCES,*sources()],check=checked,verify=verified),
          patch.object(study.managed,'schedule',scheduled),
          patch.object(study.baseline,'seal_gateway',sealed),
          patch.object(study.limits,'overlay',mounted),
          patch.object(study.wire,'install_audit',lambda arm,seed:audit.install(mode,seed)),
          patch.object(study.wire,'verify',lambda case,arm,seed:audit.verify(case,mode,seed)),
          patch.object(base,'invoke',invoke_audit)):
        stable.main()


if __name__=='__main__':
    main()
