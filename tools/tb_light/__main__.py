"""Plan a 1 s single-AP order or use an existing order's sealed profile and clock."""
import argparse
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_compact import __main__ as compact
from tools.tb_hold import __main__ as hold
from tools.tb_rate import grid
from . import timing,uplink


HERE = Path(__file__).resolve().parent
SOURCES = [HERE/k for k in ('__main__.py','gateway.py','uplink.py','timing.py')]
GRID = grid.settings(1000)


def install_ports(path,profile):
    hold.update(path,[
        ('    hold_robot.install_ports()', '''    hold_robot.install_ports()
    from tools.tb_light import timing,uplink
    timing.install_ports()'''),
        ('        self.prefix = ',f'        self.uplink = uplink.Uplink({profile!r})\n        self.prefix = '),
        ('        if status:\n            states = ','''        observed = None
        if edges is ROBOT_EDGES:
            observed = port.uplink.tf(port.motion.now,message.transforms)
            if observed is None:
                return
        elif feedback:
            sample = deserialize_message(message,msg_type)
            with port.motion_lock:
                observed = port.uplink.feedback(port.motion.now,port.motion.owner,
                    bytes(sample.goal_id.uuid).hex(),sample.feedback.number_of_recoveries)
            if observed is None:
                return
        if status:
            states = '''),
        ('        pub.publish(message)', '''        pub.publish(message)
        if observed is not None:
            observed[-1] = True'''),
        ("        with (directory/'robot-ports.json').open('x') as stream:\n            json.dump(state,stream,indent=2)",
         f"""        with (directory/'robot-ports.json').open('x') as stream:
            json.dump(state,stream,indent=2)
        uplink.save(directory,session,{profile!r},ports)""")])


def sealed_grid(plan):
    if 'tb_rate' not in plan and plan['decision_period_s']==5:
        return None  # Historical orders still require their original source bindings.
    if (plan.get('tb_rate')!=GRID or plan['decision_period_s']!=1
            or plan['tb_wifi']['mode'] not in compact.MODES or plan['tb_light']['profile'] not in uplink.PROFILES):
        raise ValueError('Expected a sealed 1 s Light order. Use tools.tb_rate for other study periods.')
    return plan['tb_rate']


def arguments(argv):
    cli = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
        usage='%(prog)s --task NAME --arm {good,load:240} [--profile {light,compact}] {plan,run,archive}')
    cli.add_argument('--profile',choices=uplink.PROFILES,
                     help='New plans default to light. Both profiles use a fixed 1 s decision period.')
    if '--evaluate' in argv:
        cli.add_argument('--evaluate',nargs=2,required=True)
        args = cli.parse_args(argv)
        rest = ['--evaluate',*args.evaluate]
        task = Path(args.evaluate[1]).parent
    else:
        cli.add_argument('--task',required=True)
        cli.add_argument('--arm',required=True,choices=compact.MODES)
        cli.add_argument('action',choices=('plan','run','archive'))
        args,extra = cli.parse_known_args(argv)
        if any(option.split('=')[0] in ('--period-s','--period-ms') for option in extra):
            cli.error('The decision period is fixed on plan and sealed thereafter')
        rest = ['--task',args.task,'--arm',args.arm,args.action,*extra]
        if args.action=='plan':
            return args.profile or 'light',rest,GRID
        task = hold.stable.study.REPO/'local-runs'/args.task
    plan = hold.wifi.read(task/'plan.json')
    profile = plan['tb_light']['profile']
    if args.profile is not None and args.profile!=profile:
        cli.error(f'--profile conflicts with sealed profile {profile}')
    return profile,rest,sealed_grid(plan)


def main():
    from tools.tb_rate import __main__ as rate
    if sys.argv[1:2]==['--physical']:
        return rate.physical(sys.argv[2:],sealed_grid)
    profile,rest,config = arguments(sys.argv[1:])
    if config is None:
        return launch(profile,rest)
    with rate.allocation_grid(config,__package__):
        launch(profile,rest)


def launch(profile,rest):
    argv = [sys.argv[0],*rest]
    config = uplink.contract(profile)
    study = hold.stable.study
    schedule,seal,check = study.managed.schedule,study.baseline.seal_gateway,study.check
    update,invoke,measure = hold.update,hold.wifi.base.invoke,compact.audit.timing

    def scheduled(*args,**kw):
        return dict(schedule(*args,**kw),tb_light=config)

    def sealed(task,order,save,period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['tb_light'] = config
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose']+f', timed robot uplink study {profile}')

    def checked(task,slot,ready,arm):
        if ready.get('tb_light')!=config or hold.wifi.read(task/'plan.json').get('tb_light')!=config:
            raise ValueError('Mismatch between uplink profile, ready and plan')
        return check(task,slot,ready,arm)

    def mounted(path,changes):
        # The compact runner's gateway substitution is the last hold overlay.
        if changes==[('/mnt/tools/tb_hold/hold_gateway.py','/mnt/tools/tb_compact/gateway.py')]:
            install_ports(path.parent/'comm/ports.py',profile)
            changes = [('/mnt/tools/tb_hold/hold_gateway.py','/mnt/tools/tb_light/gateway.py'),
                       ('    install_observer(Observer)','''    install_observer(Observer)
    from tools.tb_light import timing
    timing.install_observer(Observer)''')]
        update(path,changes)

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m','tools.tb_compact','--evaluate']:
            cmd[3] = 'tools.tb_light'
        return invoke(cmd,log)

    def measured(directory,frames,end_ns,native):
        result = measure(directory,frames,end_ns,native)
        result['timing'] = timing.verify(frames,end_ns)
        result['light'] = uplink.verify(directory.parent,profile,end_ns)
        return result

    with (patch.object(sys,'argv',argv),
          patch.object(compact,'SOURCES',[*compact.SOURCES,*SOURCES]),
          patch.object(study,'check',checked),
          patch.object(study.managed,'schedule',scheduled),
          patch.object(study.baseline,'seal_gateway',sealed),
          patch.object(hold,'update',mounted),
          patch.object(hold.wifi.base,'invoke',invoke_audit),
          patch.object(compact.audit,'timing',measured)):
        compact.main()


if __name__=='__main__':
    sys.exit(main())
