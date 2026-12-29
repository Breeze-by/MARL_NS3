"""One Light/good Wi-Fi order with an integer, physical-boundary allocation grid."""
import argparse
from contextlib import contextmanager
import inspect
from pathlib import Path
import sys
from unittest.mock import patch

from tools.tb_hold import __main__ as hold
from tools.tb_t98 import cadence, motion
from . import grid


study = hold.stable.study
SOURCES = [Path(__file__).resolve(), Path(grid.__file__).resolve()]
ORIGINAL_CONTRACT = cadence.contract
ORIGINAL_MOTION = motion.motion_period_ns


def arguments(argv):
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
        usage='%(prog)s --task NAME --arm good {plan --period-ms MS --case ID SEED SESSION,run,archive ID}')
    if '--evaluate' in argv:
        cli.add_argument('--evaluate', nargs=2, required=True)
        arm, case = cli.parse_args(argv).evaluate
        if arm != 'good':
            cli.error('Only good Wi-Fi is in scope')
        task = Path(case).parent
    else:
        cli.add_argument('--task', required=True)
        cli.add_argument('--arm', choices=('good',), required=True)
        cli.add_argument('action', choices=('plan', 'run', 'archive'))
        cli.add_argument('--period-ms', type=int, choices=grid.PERIODS_MS)
        args, extra = cli.parse_known_args(argv)
        argv = ['--task', args.task, '--arm', args.arm, args.action, *extra]
        if any(option.split('=')[0] == '--profile' for option in extra):
            cli.error('This study uses the released light profile')
        if args.action == 'plan':
            if args.period_ms is None:
                cli.error('Specify --period-ms on plan')
            return grid.settings(args.period_ms), argv
        if args.period_ms is not None:
            cli.error('Use the period already sealed in the plan')
        task = study.REPO / 'local-runs' / args.task
    return sealed_grid(study.read(task / 'plan.json')), argv


def sealed_grid(plan):
    config = grid.settings(plan['tb_rate']['period_ms'])
    if (plan['tb_rate'] != config or plan['tb_light']['profile'] != 'light' or plan['tb_wifi']['mode'] != 'good'
            or plan['decision_period_s'] != config['period_ms'] / 1000):
        raise ValueError('Unrecognized Light decision-rate order')
    return config


def overlay(task, config):
    """Expose the same slot and TTL functions to the clock, C91 and isolated vehicle nodes."""
    comm = task / 'comm'
    original = Path(cadence.__file__).read_text()
    header = original[:original.index('def contract(')]
    derived = comm / 'cadence.py'
    derived.write_text(study.limits.replace_once(Path(grid.__file__).read_text(),
        'from tools.tb_t98.cadence import MOTION, NS', header))
    compile(derived.read_text(), str(derived), 'exec')
    derived.chmod(0o444)
    port = comm / 'motion.py'
    port.write_text(Path(motion.__file__).read_text())
    hold.update(port, [(inspect.getsource(ORIGINAL_MOTION), 'from .cadence import motion_period_ns\n')])
    shim = task / 'shim/bwrap'
    site = "        sidecar = '/mnt/net01/time_controller.py'"
    shim.write_text(study.limits.replace_once(shim.read_text(), site, site + """
        if sidecar in argv or entry in argv:
            pos = argv.index('--chdir')
            for filename in ('cadence.py', 'motion.py'):
                src = Path(__file__).resolve().parents[1]/'comm'/filename
                argv[pos:pos] = ['--ro-bind', str(src), '/mnt/tools/tb_t98/'+filename]"""))
    compile(shim.read_text(), str(shim), 'exec')

    # The frozen checkpoint still has its own step_sim_seconds. Its constructor
    # timer is canceled by the real FixedStartupGate before the first spin.
    if config['episode_decisions'] > 130:
        site = "                timing = contract(profile['startup_contract'], ready['tb_t98']['decision_period_s'])"
        hold.update(comm / 'hq.py', [(site, site + f"""
                node.config = dict(node.config, episode_decisions={config['episode_decisions']})
                node.record(dict(kind='tb_rate_budget', sim=node.now(),
                    episode_decisions=node.config['episode_decisions'], period_ns=timing['decision_period_ns']))""")])
    # Preserve the original rejection. Record the actual local evidence under
    # the existing motion lock to distinguish expiry from other refusal causes.
    hold.update(comm / 'ports.py', [('call.update(accepted=False, port_refusal=True)',
        """call.update(accepted=False, port_refusal=True, port_now_ns=self.motion.now,
                                goal_ns=stamp_ns(request.goal.pose.header.stamp), owner=self.motion.owner,
                                last_goal=self.motion.last_goal, closed=uuid in self.motion.closed,
                                halted=self.motion.halted)""")])


def invoke_command(cmd, module=__package__):
    if cmd[1:3] == ['-B', 'tools/exp02/run.py']:
        return [cmd[0], '-B', '-m', module, '--physical', *cmd[3:]]
    if cmd[:5] == ['bash', 'net01/ros-python.sh', '-m', 'tools.tb_light', '--evaluate']:
        return [*cmd[:3], module, *cmd[4:]]
    return cmd


def physical(argv, read_grid):
    # The standalone EXP-02 process imports the slot grid from post_case.verify
    # after the host and observers have exited. Preserve its original exit code.
    if len(argv) != 4 or argv[0] != '--task' or argv[2] != 'run':
        raise ValueError('Expected one sealed EXP-02 run')
    task = study.REPO / 'local-runs' / argv[1]
    plan = study.read(task / 'plan.json')
    config = read_grid(plan)
    ready = study.read(task / 'prepared' / (argv[3] + '.json'))['ready']
    if (config is None or ready['tb_rate'] != config or ready['tb_wifi'] != plan['tb_wifi']
            or ready['tb_light'] != plan['tb_light']):
        raise ValueError('Wrong physical order')
    with (patch.object(sys, 'argv', ['tools/exp02/run.py', *argv]),
          patch.multiple(cadence, contract=grid.contract, schedule_ns=grid.schedule_ns)):
        return study.run.main()


@contextmanager
def allocation_grid(config, module):
    """Apply one order's grid to planning, dispatch and both post-exit processes."""
    seconds = config['period_ms'] / 1000
    schedule, seal, check = study.managed.schedule, study.baseline.seal_gateway, study.check
    mount, files, invoke = hold.overlay, study.limits.overlays, study.base.invoke

    # Only the sealed communication CLI owns the period. The released inner
    # parser takes its default on plan and re-reads the real period on run.
    entry = study.limits.with_limits(study.main, [
        ("""        if len(cases)!=1 or period_s!=5:
            raise ValueError('Expected one 5-second Waffle order')""",
         f"""        if args.action == 'plan':
            period_s = {seconds!r}
        if len(cases)!=1 or period_s!={seconds!r}:
            raise ValueError('Expected one Waffle decision-rate order')""")])

    def scheduled(name, cases, period):
        return dict(schedule(name, cases, period), tb_rate=config)

    def sealed(task, order, save, period):
        seal(task, order, save, period)
        ready = order['ready']
        ready['tb_rate'] = config
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose'] + f", full F1+A2+C0 grid and new goal TTL {config['period_ms']} ms")

    def checked(task, slot, ready, arm):
        if (study.read(task / 'plan.json')['tb_rate'] != config or ready['tb_rate'] != config
                or slot['decision_period_s'] != seconds
                or ready['tb_t98']['startup_contract']['decision_period_ns'] != config['period_ns']):
            raise ValueError('Decision grid differs from sealed plan')
        return check(task, slot, ready, arm)

    def mounted(task, runner, mode):
        mount(task, runner, mode)
        overlay(task, config)

    def contract(base, period):
        # The pre-existing tbd2001 motion build is verified on its original grid.
        return ORIGINAL_CONTRACT(base, period) if period == 5 else grid.contract(base, period)

    with (patch.multiple(study, main=entry, check=checked, SOURCES=[*study.SOURCES, *SOURCES]),
          patch.object(study.managed, 'schedule', scheduled),
          patch.multiple(study.baseline, seal_gateway=sealed, contract=contract, schedule_ns=grid.schedule_ns),
          patch.multiple(cadence, contract=grid.contract, schedule_ns=grid.schedule_ns),
          patch.object(motion, 'motion_period_ns', grid.motion_period_ns),
          patch.object(hold, 'overlay', mounted),
          patch.object(study.limits, 'overlays',
                       lambda t: [*files(t), t / 'comm/cadence.py', t / 'comm/motion.py']),
          patch.object(study.base, 'invoke', lambda cmd, log: invoke(invoke_command(cmd, module), log))):
        yield


def main():
    if sys.argv[1:2] == ['--physical']:
        return physical(sys.argv[2:], sealed_grid)
    from tools.tb_light.__main__ import launch
    config, rest = arguments(sys.argv[1:])
    with allocation_grid(config, __package__):
        launch('light', rest)


if __name__ == '__main__':
    sys.exit(main())
