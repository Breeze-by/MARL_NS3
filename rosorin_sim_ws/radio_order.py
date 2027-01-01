"""Task-local capture of all Wi-Fi transmissions and isolated endpoint startup."""
from pathlib import Path
import shutil
from unittest.mock import patch

import team
from tools.tb_wifi import radio
from tools.tb_hold.__main__ import update

BUILD = team.REPO/'local-runs/tbradio30'
EXE = BUILD/'native/wifi-link'
original = team.shared_overlay

# Executed immediately after chroot, before the business executable starts.
# No shared output directory between domains, no additional ROS participants.
WITNESS = """
    profile = Path('/tmp/dds.xml').read_text()
    report = dict(role=role, domain=int(os.environ['ROS_DOMAIN_ID']), pid=os.getpid(),
        session=data['network']['session_id'], program=Path(argv[0]).name,
        source=next((Path(a).name for a in argv if a.endswith('.py')), None),
        ipc=ipc, shm_device=os.stat('/dev/shm').st_dev,
        shm_private=os.stat('/dev/shm').st_dev == os.stat('/').st_dev,
        udp_only=('<useBuiltinTransports>false</useBuiltinTransports>' in profile
                  and '<type>UDPv4</type>' in profile and '<address>127.0.0.1</address>' in profile
                  and os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=='/tmp/dds.xml'),
        secure=os.environ['ROS_SECURITY_ENABLE']=='true' and os.environ['ROS_SECURITY_STRATEGY']=='Enforce',
        domain_dirs=sorted(p.name for p in ROOT.iterdir()),
        visible_configs=sorted(p.name for p in config.parent.iterdir()),
        private_output=(case.stat().st_dev,case.stat().st_ino)==output_id,
        simulation_files=any((case/p).exists() for p in ('wifi','bag','network-gateway.json',
                               'ros-delay-queue.json','robot-ports.json','effective_world.sdf')))
    with (case/f'endpoint-{os.getpid()}.json').open('x') as out:
        json.dump(report,out)
    if not (report['shm_private'] and report['udp_only'] and report['secure']
            and report['domain_dirs']==[str(domain)] and report['private_output']
            and report['visible_configs']==[config.name] and not report['simulation_files']):
        raise RuntimeError('Endpoint isolation evidence failed')
"""


def overlay(task, period, mecanum):
    runner, shims = original(task, period, mecanum)
    dst = task/'rosorin'
    for source in (Path(__file__), BUILD/'wifi-link.cc', BUILD/'build.sh'):
        shutil.copy2(source, dst/source.name)
    # Both the worker and the independent post-run verifier bind the same build.
    setup = ("    from tools.tb_wifi import radio\n"
             f"    radio.ONLINE_EXE = radio.ROOT/{str(EXE.relative_to(team.REPO))!r}\n")
    entry = "if __name__=='__main__':\n"
    shutil.copy2(team.REPO/'tools/tb_light/gateway.py', dst/'radio_gateway.py')
    update(dst/'radio_gateway.py', [(entry,entry+setup)])
    update(dst/'native_order.py', [('    from importlib import import_module',
                                   setup+'    from importlib import import_module')])
    shutil.copy2(team.REPO/'tools/tb_t98/endpoint.py', dst/'endpoint.py')
    update(dst/'endpoint.py', [('    os.chroot(root)', """    ipc = os.readlink('/proc/self/ns/ipc')
    output_id = private.stat().st_dev, private.stat().st_ino
    os.chroot(root)""" + WITNESS)])
    site = "            shim = '/mnt/'"
    update(task/'shim/bwrap', [(site, """            capture = Path(__file__).resolve().parents[1]/'rosorin'
            argv[pos:pos] = ['--ro-bind', str(capture/'endpoint.py'), '/mnt/tools/tb_t98/endpoint.py']
""" + site)])
    (task/'shim/bwrap').chmod(0o755)
    return runner, shims


if __name__ == '__main__':
    with patch.object(team,'shared_overlay',overlay), patch.object(radio,'ONLINE_EXE',EXE), team.platform():
        team.light.main()
