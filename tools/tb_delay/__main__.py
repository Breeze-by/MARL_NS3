"""Managed Waffle v2.3 single orders with an extra one-way MR3 wall delay."""
import argparse
from pathlib import Path
import re
import shutil
import sys
from unittest.mock import patch

from tools.tb_t98 import __main__ as managed, baseline, motion_build
from tools.tb_t98.baseline import REPO, read, run
from . import wire


SOURCES = [Path(__file__).resolve(), Path(wire.__file__).resolve(),
           Path(managed.__file__).resolve(), REPO/'tools/run_archive.py']
released_overlay = baseline.overlay
released_validate = baseline.validate_order


def delay(ms):
    wire.delay_ns(ms)
    return dict(base='D0', one_way_wall_ms=ms, supervision_flows=list(wire.SUPERVISION))


def reuse_build(source):
    """Copy only the four sealed drive/SLAM products. Build the observers per task."""
    if not re.fullmatch('tb[a-z0-9-]{1,10}',source):
        raise ValueError('Expected a Waffle build task')
    previous = REPO/'local-runs'/source
    plan = read(previous/'plan.json')
    if previous.resolve() != previous or plan['task'] != source or plan['baseline'] != baseline.BASELINE:
        raise ValueError('Expected a local v2.3 work order')
    slot, = plan['slots']
    name = slot['identity']
    baseline.batch.condition(name)
    ready = read(previous/'prepared'/f'{name}.json')['ready']
    baseline.validate_order(previous,slot,ready)
    bound = ready['exp02']['source_bindings']
    inputs = motion_build.SOURCES + [p for p in baseline.SOURCES if p.is_relative_to(baseline.SLAM)]
    if not run.file_bindings(inputs).items() <= bound.items():
        raise ValueError('Drive or SLAM sources changed since the build')

    def copy(task):
        for path in motion_build.BINDINGS:
            src, dest = previous/path, task/path
            dest.parent.mkdir(exist_ok=True)
            shutil.copy2(src,dest)
            if run.digest(dest) != bound[run.relative(src)]:
                raise ValueError(f'Unsealed build product: {src}')
    return copy


def runner_overlay(task, period_s, ms):
    # Add the hook after applying both original stop patches, before the
    # planner seals the runner in the host, boot and coordination bindings.
    runner, shims = released_overlay(task,period_s)
    text = runner.read_text()
    anchor = '        from tools.tb_t98.runtime import Monitor\n'
    if text.count(anchor) != 1:
        raise ValueError('Unknown T98 runner')
    hook = f'        from tools.tb_delay.wire import install\n        install({ms})\n'
    runner.chmod(0o644)
    runner.write_text(text.replace(anchor,hook+anchor))
    runner.chmod(0o444)
    return runner, shims


def check(task, slot, ready, ms):
    released_validate(task,slot,ready)
    name = slot['identity']
    runner = task/'t98-runner.py'
    bindings = ready['exp02']['source_bindings']
    required = run.file_bindings([task/'plan.json',runner,baseline.batch.CODE/'gateway.py',*SOURCES])
    if (ready.get('mr3_delay') != delay(ms)
            or type(ready['mr3_delay']['one_way_wall_ms']) is not int
            or ready['case_relative_phase'] != run.relative(task/name)
            or ready['protocol_relative_phase'] != run.relative(task/'prepared'/f'{name}.json')
            or ready['fixed_seeds']['network_seed'] != slot['network_seed']
            or ready['source_sha256_relative_worktree'][baseline.batch.RUNNER_KEY] != bindings[run.relative(runner)]
            or not required.items() <= bindings.items()
            or not required.items() <= ready['coordination_variant']['source_sha256'].items()):
        raise ValueError(f'{name}: MR3 delay or input binding mismatch')


def audit(task, slot, ms, retry):
    name = slot['identity']
    record = dict(case=name,session=slot['session'],mr3_delay=delay(ms))
    path = task/'delay-audit'/f'{name}.json'
    if retry:
        # Storage-only retries may encounter an already compressed queue.
        check(task,slot,read(task/'ready'/f'{name}.json'),ms)
        proof = read(path)
        if proof['state'] != 'VERIFIED' or not record.items() <= proof.items():
            raise ValueError('Missing verified MR3 audit for archive retry')
        return
    path.parent.mkdir(exist_ok=True)
    try:
        check(task,slot,read(task/'ready'/f'{name}.json'),ms)
        evidence = wire.verify(task/name,ms)
    except Exception as error:
        run.save(path,dict(record,state='FAILED',error=str(error)))
        raise
    run.save(path,dict(record,state='VERIFIED',evidence=evidence))


def main():
    parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    parser.add_argument('--task',required=True)
    parser.add_argument('--delay-ms',type=int,choices=wire.DELAYS,required=True)
    commands = parser.add_subparsers(dest='action',required=True)
    plan = commands.add_parser('plan')
    plan.add_argument('--case',action='append',nargs=3,metavar=('ID','PHYSICS_SEED','SESSION'),required=True)
    plan.add_argument('--reuse-build',metavar='TASK')
    execute = commands.add_parser('run')
    execute.add_argument('--limit',type=int,choices=(1,),default=1)
    execute.add_argument('--keep-raw',action='store_true')
    commands.add_parser('archive').add_argument('case')
    args = parser.parse_args()
    ms = args.delay_ms
    schedule, seal, finish = managed.schedule, baseline.seal_gateway, managed.finish
    build = motion_build.build
    argv = [sys.argv[0],'--task',args.task,args.action]
    if args.action == 'plan':
        if len(args.case) != 1:
            parser.error('Expected exactly one case per task')
        argv += ['--case',*args.case[0]]
        if args.reuse_build:
            build = reuse_build(args.reuse_build)
    elif args.action == 'archive':
        argv.append(args.case)
    elif args.keep_raw:
        argv.append('--keep-raw')

    def scheduled(name, cases, period_s=5):
        if len(cases) != 1 or period_s != 5:
            raise ValueError('One 5-second work order per MR3 delay task')
        return dict(schedule(name,cases,period_s),mr3_delay=delay(ms))

    def sealed(task, order, save, period_s):
        seal(task,order,save,period_s)
        ready = order['ready']
        ready['mr3_delay'] = delay(ms)
        ready['formal_checkpoint']['scope'] = ready['purpose'] = (
            ready['purpose'] + f', D0 plus {ms} ms one-way MR3 wall delay including flows 89/95')
        if args.reuse_build:
            ready['mr3_build_source'] = args.reuse_build

    def verified(task, slot, keep_raw=False):
        audit(task,slot,ms,args.action == 'archive')
        finish(task,slot,keep_raw)

    with (patch.object(sys,'argv',argv), patch.object(motion_build,'build',build),
          patch.multiple(managed,schedule=scheduled,finish=verified),
          patch.multiple(baseline,SOURCES=[*baseline.SOURCES,*SOURCES],seal_gateway=sealed,
                         overlay=lambda task,period: runner_overlay(task,period,ms),
                         validate_order=lambda task,slot,ready: check(task,slot,ready,ms))):
        managed.main()


if __name__ == '__main__':
    main()
