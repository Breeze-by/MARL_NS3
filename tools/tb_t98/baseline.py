"""Frozen Waffle F1+A2+C0, ROS-direct, central T98 orderly stop."""
from pathlib import Path
import subprocess
from unittest.mock import patch

from . import batch
from .batch import REPO, base, read, run

BASELINE = 'waffle-f1-a2-c0-v1'
STOP = 't98-spin-exit-v1'
CLOCK = REPO/'net01/time_controller.py'
TEMPLATE = REPO/'inputs/navigation-stage-v3/template.json'
# These three files implement only the dispatch-stop handshake. No reservation
# coordinator, solver, relay or previous task is installed.
FIX = REPO/'tools/exp08'
SOURCES = [Path(__file__).resolve(), CLOCK, FIX/'t98_stop.patch',
           FIX/'time_stop.patch', FIX/'stop_barrier.py']
original_schedule = batch.schedule
original_overlay = batch.runner_overlay
original_execute = batch.execute
original_plan = batch.plan


def schedule(name, cases):
    manifest = original_schedule(name, cases)
    if any(not s['identity'].endswith('f1a2') for s in manifest['slots']):
        raise ValueError('The Waffle baseline requires a map, number 1–99 and f1a2')
    return dict(manifest, baseline=BASELINE, stop_revision=STOP)


def overlay(task):
    runner, shims = original_overlay(task)
    controller = task/'time_controller.py'
    for change, args in [('t98_stop.patch', [runner]), ('time_stop.patch', ['-o',controller,CLOCK])]:
        with (FIX/change).open('rb') as stream:
            subprocess.run(['patch','--batch','--fuzz=0',*args], stdin=stream, cwd=REPO, check=True)
    runner.chmod(0o444)
    controller.chmod(0o444)

    # This controller starts before the GZ01 boot process. Mount the change
    # only in its namespace, leaving the original adapter checks in force.
    shim = task/'shim/bwrap'
    text = shim.read_text()
    site = "        if entry in argv:"
    if text.count(site) != 1:
        raise ValueError('Unexpected boot shim')
    mount = """        sidecar = '/mnt/net01/time_controller.py'
        if sidecar in argv:
            ready = load(Path(os.environ['EXP02_HOST_READY']))
            directory = '/mnt/' + ready['case_relative_phase'] + '.time-control'
            net = ready['network']
            if argv[argv.index(sidecar)+1:] != ['--ack-socket', directory+'/ack.sock',
                    '--output', directory+'/coordinator.json', '--session-id', str(net['session_id']),
                    '--execution-profile', net['execution_profile']]:
                raise RuntimeError('Unexpected baseline time controller')
            source = Path(__file__).resolve().parents[1]/'time_controller.py'
            key = source.relative_to(source.parents[2]).as_posix()
            if hashlib.sha256(source.read_bytes()).hexdigest() != ready['exp02']['source_bindings'][key]:
                raise RuntimeError('Changed baseline time controller')
            pos = argv.index('--chdir')
            argv[pos:pos] = ['--ro-bind', str(source), sidecar]
"""
    shim.write_text(text.replace(site, mount+site))
    return runner, shims


def plan(task, manifest):
    # orders.prepare binds and snapshots these files alongside the original
    # sources, after runner_overlay has created the task-local controller.
    sources = batch.sources

    def bound(config):
        return sources(config) + SOURCES + [task/'time_controller.py']

    with (patch.object(run, 'TEMPLATE', TEMPLATE),
          patch.multiple(batch, runner_overlay=overlay, sources=bound)):
        original_plan(task, manifest)


def validate_order(task, slot, ready):
    name = slot['identity']
    config = batch.condition(name)
    coord = ready['coordination_variant']
    bindings = ready['exp02']['source_bindings']
    required = [TEMPLATE, *SOURCES, task/'time_controller.py', task/'t98-runner.py', task/'shim/bwrap']
    if ready['exp02']['baseline_template'] != run.relative(TEMPLATE):
        raise ValueError('Wrong baseline template')
    if (not name.endswith('f1a2') or not config.items() <= ready['exp05_maps'].items()
            or ready['fixed_seeds']['physics_seed'] != slot['physics_seed']
            or ready['network']['session_id'] != slot['session']
            or not ready['network']['direct_reference'] or ready['network']['ros_delay']['condition'] != 'A0'
            or coord['hq_bootstrap'] != 'tools/tb_compare/hq.py'
            or coord['localization_launcher'] != 'net01/navigation_stage/continuous_slam_launch.py'
            or ready['tb_t98']['runner'] != run.relative(task/'t98-runner.py')
            or any(run.relative(p) not in bindings or
                   bindings[run.relative(p)] != coord['source_sha256'][run.relative(p)] for p in required)):
        raise ValueError(f'{name}: order does not match the F1+A2+C0 baseline')


def stop_evidence(task, slot, reason, window):
    name = slot['identity']
    final = read(task/(name+'.time-control')/'coordinator.json')['final']
    if final.get('exp08_stop_revision') != STOP or final['session_id'] != slot['session']:
        raise ValueError('Missing baseline time controller witness')
    barrier = final['attempt_entry_barrier']
    retired = barrier.get('retired')
    if reason == 't98_reached':
        request = read(task/name/'t98-stop-request.json')
        if (request['session_id'] != slot['session'] or request['bound_ns'] != round(window['end'] * 1e9)
                or (retired is not None and (not request.items() <= retired.items()
                                             or retired['slot_ns'] != barrier['next_slot_ns']))):
            raise ValueError('Inconsistent T98 stop request')
    elif retired is not None:
        raise ValueError('No barrier retirement on a budget stop')
    return dict(baseline=BASELINE, stop_revision=STOP, retired=retired)


def execute(task, slot):
    validate_order(task, slot, read(task/'prepared'/f"{slot['identity']}.json")['ready'])
    record = base.record

    def witnessed(task, slot, state, **fields):
        if state == 'AUDITED':
            fields.update(stop_evidence(task, slot, fields['end_reason'], fields['actual_window']))
        return record(task, slot, state, **fields)

    with patch.object(base, 'record', witnessed):
        original_execute(task, slot)


def main():
    with patch.multiple(batch, schedule=schedule, plan=plan, execute=execute):
        batch.main()


if __name__ == '__main__':
    main()
