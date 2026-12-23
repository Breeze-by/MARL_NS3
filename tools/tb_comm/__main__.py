"""One explicitly sealed Waffle v2.3 simulation-clock communication order."""
import argparse
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_delay.__main__ import reuse_build
from tools.tb_t98 import __main__ as managed, baseline, motion_build
from tools.tb_t98.baseline import REPO, base, read, run
from . import limits, wire


BUILD = 'tbd2001'
SOURCES = [Path(path).resolve() for path in
           (__file__, wire.__file__, limits.__file__, managed.__file__,
            REPO/'tools/run_archive.py', REPO/'tools/tb_delay/__main__.py')]


def check(task, slot, ready, arm):
    baseline.validate_order(task,slot,ready)
    config = wire.profile(arm,slot['physics_seed'])
    required = run.file_bindings([task/'plan.json',task/'t98-runner.py',task/'shim/bwrap',
                                  *SOURCES,*limits.overlays(task)])
    if (ready['tb_comm'] != config or ready['mr3_build_source'] != BUILD
            or ready['fixed_seeds']['network_seed'] != slot['network_seed']
            or ready['case_relative_phase'] != run.relative(task/slot['identity'])
            or ready['source_sha256_relative_worktree'][baseline.batch.RUNNER_KEY] != required[
                run.relative(task/'t98-runner.py')]
            or not limits.SOURCE.items() <= ready['source_freshness'].items()
            or not limits.RECEIPT.items() <= ready['receipt_freshness'].items()
            or any(ready['behavior_contract'][key] != ready[key] for key in
                   ('source_freshness','receipt_freshness'))
            or ready['behavior_contract']['robot_mask_max_age_sim_ns'] != limits.MASK_NS
            or ready['behavior_contract']['action_readiness_sim_ns'] != 800_000_000
            or not required.items() <= ready['exp02']['source_bindings'].items()
            or not required.items() <= ready['coordination_variant']['source_sha256'].items()):
        raise ValueError('Communication order, limits or input bindings differ from plan')
    return config


def evaluate(case, arm):
    """Enter through ros-python.sh, in the same ROS environment as the release audit."""
    from tools.tb_t98 import audit
    task = case.parent
    slot, = read(task/'plan.json')['slots']
    check(task.resolve(),slot,read(task/'ready'/f'{case.name}.json'),arm)
    limits.install_audit()
    wire.install_audit(arm,slot['physics_seed'])
    audit.evaluate(case,audit.check_exit(case))


def verify(task, slot, arm, retry):
    name = slot['identity']
    config = check(task,slot,read(task/'ready'/f'{name}.json'),arm)
    record = dict(case=name,session=slot['session'],tb_comm=config)
    path = task/'comm-audit'/f'{name}.json'
    if retry:
        saved = read(path)
        if saved['state']!='VERIFIED' or not record.items() <= saved.items():
            raise ValueError('Missing verified communication evidence for archival')
        return
    path.parent.mkdir(exist_ok=True)
    try:
        evidence = wire.verify(task/name,arm,slot['physics_seed'])
        ages = limits.evidence(task/name,read(task/'audit'/f'{name}.json'))
    except Exception as exc:
        run.save(path,dict(record,state='FAILED',error=str(exc)))
        raise
    run.save(path,dict(record,state='VERIFIED',evidence=evidence,limits=ages))


def main():
    if sys.argv[1:2] == ['--evaluate']:
        return evaluate(Path(sys.argv[3]),sys.argv[2])
    parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument('--task',required=True)
    parser.add_argument('--arm',choices=wire.ARMS,required=True)
    commands = parser.add_subparsers(dest='action',required=True)
    plan = commands.add_parser('plan')
    plan.add_argument('--case',nargs=3,metavar=('ID','PHYSICS_SEED','SESSION'),required=True)
    plan.add_argument('--reuse-build',choices=(BUILD,),default=BUILD)
    execute = commands.add_parser('run')
    execute.add_argument('--limit',type=int,choices=(1,),default=1)
    execute.add_argument('--keep-raw',action='store_true')
    commands.add_parser('archive').add_argument('case')
    args = parser.parse_args()
    arm = args.arm
    argv = [sys.argv[0],'--task',args.task,args.action]
    build = motion_build.build
    if args.action == 'plan':
        argv += ['--case',*args.case]
        build = reuse_build(args.reuse_build)
    elif args.action == 'archive':
        argv.append(args.case)
    elif args.keep_raw:
        argv.append('--keep-raw')

    schedule, seal, finish = managed.schedule, baseline.seal_gateway, managed.finish
    overlay, sources, invoke = baseline.overlay, baseline.task_sources, base.invoke
    launch = baseline.execute

    def scheduled(name, cases, period_s=5):
        if len(cases)!=1 or period_s!=5:
            raise ValueError('Expected one 5-second Waffle order')
        return dict(schedule(name,cases,period_s),tb_comm=wire.profile(arm,int(cases[0][1])))

    def mounted(task, period):
        runner, shims = overlay(task,period)
        limits.overlay(task,runner,arm,int(args.case[1]))
        return runner,shims

    def sealed(task, order, save, period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['tb_comm'] = wire.profile(arm,ready['fixed_seeds']['physics_seed'])
        ready['mr3_build_source'] = BUILD
        ready['source_freshness'].update(limits.SOURCE)
        ready['receipt_freshness'].update(limits.RECEIPT)
        ready['behavior_contract'].update(source_freshness=ready['source_freshness'],
            receipt_freshness=ready['receipt_freshness'],robot_mask_max_age_sim_ns=limits.MASK_NS,
            action_readiness_sim_ns=800_000_000)
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose'] + f', MR3 simulation study {arm}, relaxed peer freshness for all arms')

    def invoke_study(cmd, log):
        if cmd[2:4] == ['-m','tools.tb_t98.audit']:
            cmd = ['bash','net01/ros-python.sh','-m','tools.tb_comm','--evaluate',arm,cmd[4]]
        return invoke(cmd,log)

    def checked_run(task, slot):
        check(task,slot,read(task/'prepared'/f"{slot['identity']}.json")['ready'],arm)
        launch(task,slot)

    def verified(task, slot, keep_raw=False):
        verify(task,slot,arm,args.action=='archive')
        finish(task,slot,keep_raw)

    with (patch.object(sys,'argv',argv), patch.object(motion_build,'build',build),
          patch.multiple(managed,schedule=scheduled,finish=verified),
          patch.object(base,'invoke',invoke_study),
          patch.multiple(baseline,SOURCES=[*baseline.SOURCES,*SOURCES],seal_gateway=sealed,
                         task_sources=lambda t:sources(t)+limits.overlays(t),overlay=mounted,execute=checked_run)):
        managed.main()


if __name__ == '__main__':
    main()
