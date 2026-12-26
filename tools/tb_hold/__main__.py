"""Gazebo-only stale observation study. Reuse the sealed stable and Wi-Fi orders."""
import argparse
from functools import partial
import inspect
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_comm import limits, wire
from tools.tb_stable import __main__ as stable
from tools.tb_wifi import __main__ as wifi, radio
from . import audit, hq, map_delay, robot


HERE = Path(__file__).resolve().parent
STUDY = robot.STUDY
SOURCES = [HERE/name for name in ('__main__.py','hold_gateway.py','hq.py','robot.py','audit.py','map_delay.py')]
MAP_ENTRY = 'tools/tb_t98/map_identity.py'


def install_producer():
    """Embedded inside the isolated central peer producer. Preserve actual source ages."""
    import business_peer
    import inspect
    import textwrap

    publish = business_peer.BusinessPeer.publish_masks
    source = textwrap.dedent(inspect.getsource(publish))
    site = '    for robot in self.localization_invalid:'
    if source.count(site)!=1:
        raise ValueError('Unknown peer producer')
    source = source.replace(site,'''    held = {}
    if 20 <= now < 140:
        for robot, reason in list(failures.items()):
            if reason not in ('stale_odom','stale_localization_correction'):
                continue
            a = ages[robot]
            if (-CLOCK_QUANTUM-1e-6 <= a['source'] <= now and 0 <= a['receipt'] <= now
                    and -CORRECTION_FUTURE-1e-6 <= a['correction'] <= now):
                held[robot] = failures.pop(robot)
''' + site)
    source = source.replace('dict(state,delivery_timing=timing)', 'dict(state,held_sources=held,delivery_timing=timing)')
    namespace = {}
    exec(compile(source,inspect.getfile(publish),'exec'),vars(business_peer),namespace)
    business_peer.BusinessPeer.publish_masks = namespace['publish_masks']


def install_merge(shared):
    """Keep publishing from all last-received grids without changing their timestamps."""
    import inspect
    original = shared.merge_node
    source = inspect.getsource(original)
    old = 'not 0 <= now - value <= MAX_SOURCE_AGE_SIM_S'
    if source.count(old)!=1:
        raise ValueError('Unknown shared map age check')
    source = source.replace(old, 'not (0 <= value <= now and (now-value <= MAX_SOURCE_AGE_SIM_S or 20 <= now < 140))')
    namespace = {}
    exec(compile(source,inspect.getfile(original),'exec'),vars(shared),namespace)
    shared.merge_node = namespace['merge_node']


def update(path, changes):
    text = path.read_text()
    for old,new in changes:
        text = limits.replace_once(text,old,new)
    compile(text,str(path),'exec')
    path.chmod(0o644)
    path.write_text(text)
    path.chmod(0o444)


def overlay(task,runner,mode):
    comm = task/'comm'
    site = '    observer = Observer(args.directory,'
    monitor = '        from tools.tb_t98.runtime import Monitor'
    if mode=='burst':
        update(runner,[(monitor,"""        from tools.tb_hold import burst
        burst.install()
"""+monitor)])
    update(runner,[(site,'''    from tools.tb_hold.audit import install_observer
    install_observer(Observer)
'''+site),(monitor,'''        from tools.tb_t98 import runtime
        runtime.WRAPPER = '/mnt/tools/tb_hold/hold_gateway.py'
'''+monitor)])
    sent = '                    output.publish(command)'
    update(comm/'ports.py',[(sent,sent+"""
                    hold_robot.note_command(self.motion,command)"""),
                             ('    install_ports()','''    install_ports()
    from tools.tb_hold import robot as hold_robot
    hold_robot.install_ports()''')])
    # C91 sees only its original, read-only code and calibration. Embed the
    # study functions in its entries instead of exposing the research tree.
    site = '            import active_route_guard'
    update(comm/'hq.py',[('def main():',inspect.getsource(hq.install)+'\ninstall_hold = install\n\ndef main():'),
                          (site,'            install_hold()\n'+site)])
    site = '    import bound_peer'
    update(comm/'transport_qos.py',[(site,site+'\n    install_producer()'),
        ('if __name__ == \'__main__\':\n    install_profile(',inspect.getsource(install_producer)+
        "\nif __name__ == '__main__':\n    install_profile(")])
    entry = comm/'map_identity.py'
    entry.write_text((limits.ROOT/MAP_ENTRY).read_text())
    site = '    original = shared.merge_node'
    update(entry,[(site,'    install_merge(shared)\n'+site),('def main():',inspect.getsource(install_merge)+'\ndef main():')])
    shim = task/'shim/bwrap'
    site = "            shim = '/mnt/'"
    shim.write_text(limits.replace_once(shim.read_text(),site,
        f"""            source = Path(__file__).resolve().parents[1]/'comm'/'map_identity.py'
            argv[pos:pos] = ['--ro-bind',str(source),'/mnt/{MAP_ENTRY}']
"""+site))


def main():
    if sys.argv[1:2]==['--evaluate']:
        mode = sys.argv[2]
        argv = sys.argv
        delay_ns = wifi.read(Path(sys.argv[3]).parent/'plan.json').get('map_delay_ns')
    else:
        parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
            usage='%(prog)s --task NAME --arm MODE [--map-delay-s S] {plan --case ID SEED SESSION,run,archive ID}')
        parser.add_argument('--arm',required=True,choices=(*wire.ARMS,*radio.ONLINE_MODES,'burst'))
        parser.add_argument('--map-delay-s',type=float,help='Extra R92 seconds for uplink SLAM maps on good Wi-Fi')
        args,rest = parser.parse_known_args()
        mode = args.arm
        argv = [sys.argv[0],'--arm',mode,*rest]
        delay_ns = None
        if args.map_delay_s is not None:
            if mode!='good' or not 0<=args.map_delay_s<float('inf'):
                parser.error('--map-delay-s requires --arm good and a nonnegative finite delay')
            delay_ns = round(args.map_delay_s*wire.NS)
    inputs = list(SOURCES)
    if mode=='burst':
        from . import burst
        burst.install()
        inputs.extend((HERE/'burst.py',burst.DEV/'wifi-link.cc'))
    entry = wifi if mode in radio.ONLINE_MODES else stable
    study = stable.study
    schedule,seal,check = study.managed.schedule,study.baseline.seal_gateway,study.check
    mount,files,invoke = limits.overlay,limits.overlays,wifi.base.invoke

    def scheduled(*args,**kw):
        return dict(schedule(*args,**kw),tb_hold=STUDY,map_delay_ns=delay_ns)

    def sealed(task,order,save,period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['map_delay_ns'] = delay_ns
        ready['tb_hold'] = ready['behavior_contract']['remote_observation_policy'] = STUDY
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose']+', Gazebo only: use last received remote observations, log age exceedances')

    def checked(task,slot,ready,arm):
        plan = wifi.read(task/'plan.json')
        if (ready.get('tb_hold')!=STUDY or plan.get('tb_hold')!=STUDY
                or ready.get('map_delay_ns')!=delay_ns or plan.get('map_delay_ns')!=delay_ns
                or ready['behavior_contract'].get('remote_observation_policy')!=STUDY
                or ('tb_wifi' in ready)!=(entry is wifi)):
            raise ValueError('Wrong hold study or transport')
        return check(task,slot,ready,arm)

    def mounted(task,runner,arm,seed):
        mount(task,runner,arm,seed)
        overlay(task,runner,mode)

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m',entry.__package__,'--evaluate']:
            cmd[3] = 'tools.tb_hold'
        return invoke(cmd,log)

    timing = wifi.audit.timing

    def timed(directory,frames,end_ns,native):
        result = timing(directory,frames,end_ns,native)
        if delay_ns is not None:
            result['map_delay'] = map_delay.verify(frames,end_ns,delay_ns)
        return result

    install = partial(wifi.audit.install,separate_flows=map_delay.MAPS if delay_ns else ())
    with (patch.object(sys,'argv',argv),
          patch.multiple(wifi.audit,install=install,timing=timed),
          patch.multiple(study,SOURCES=[*study.SOURCES,*inputs],check=checked),
          patch.object(study.managed,'schedule',scheduled),
          patch.object(study.baseline,'seal_gateway',sealed),
          patch.multiple(limits,overlay=mounted,overlays=lambda t:[*files(t),t/'comm/map_identity.py'],
                         install_audit=audit.install_audit,evidence=audit.evidence),
          patch.object(wifi.base,'invoke',invoke_audit)):
        entry.main()


if __name__=='__main__':
    main()
