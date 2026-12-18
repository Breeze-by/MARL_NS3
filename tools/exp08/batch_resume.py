"""EXP-08 ring pilot continuation. The failed office slot remains in tb8pns18."""
from contextlib import contextmanager
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from . import batch, batch_ns as ns, plan
from .batch import CODE, REPO, RUNS, read, run

NAME = 'tb8rns18'
FIRST = 2026138101
PRIOR = RUNS/'tb8pns18'
FAILED = 'd1f1a2c0'
PROOF = PRIOR/'post-exit'/FAILED/'proof.json'
CONTROL = PRIOR/(FAILED+'.time-control')/'coordinator.json'
TIME = REPO/'net01/time_controller.py'
RING = plan.PILOT[1:]
ORIGINAL = plan.manifest(PRIOR.name, 'pilot', 2026135101)


def predecessor():
    slots = ORIGINAL['slots']
    done = batch.progress(PRIOR)
    if (read(PRIOR/'plan.json') != ORIGINAL or len(done) != 5 or
            any(row['identity'] != slot['identity'] or row['session'] != slot['session']
                or row['state'] != 'AUDITED' or row['review_gap'] or row['positive_contact']
                for row,slot in zip(done,slots)) or
            any(batch.base.states(PRIOR,s['identity']) for s in slots[6:])):
        raise ValueError('Unexpected EXP-08 v2 prefix')
    last = batch.base.states(PRIOR,FAILED)[-1]
    proof = read(PROOF)
    run.run_batch.verify_post_exit(proof,read(PRIOR/'prepared'/f'{FAILED}.json')['slot'])
    final = read(CONTROL)['final']
    if (last['state'] != 'STOPPED_WITH_CLOSURE' or last['host_returncode'] != 1
            or proof['original_end_reason'] != 't98_reached'
            or proof['engineering_checks']['clock'] is not False
            or final['session_id'] != slots[5]['session']
            or final['failure'] != 'actual_clock_progress_wall_timeout'):
        raise ValueError('Missing original T98 clock failure')


def sources():
    return [*ns.version_sources(), Path(__file__).resolve(), CODE/'t98_stop.patch',
            CODE/'time_stop.patch', CODE/'stop_barrier.py', TIME, PRIOR/'plan.json',
            PRIOR/'progress.jsonl', PRIOR/'execution.jsonl', PROOF, CONTROL]


def overlay(task):
    runner,shims = ns.overlay(task)
    controller = task/'time_controller.py'
    for change,source,target in [('t98_stop.patch',runner,runner),('time_stop.patch',TIME,controller)]:
        with (CODE/change).open('rb') as stream:
            args = [] if source == target else ['-o',target]
            subprocess.run(['patch','--batch','--fuzz=0',*args,source],stdin=stream,cwd=REPO,check=True)
        target.chmod(0o444)
    # The coordinator starts before boot_network. Only its own namespace gets
    # the new sidecar. Keep the original adapter file and boot checks intact.
    shim = task/'shim/bwrap'
    site = "        if entry in argv:"
    mount = """        sidecar = '/mnt/net01/time_controller.py'
        if sidecar in argv:
            ready = load(Path(os.environ['EXP02_HOST_READY']))
            directory = '/mnt/' + ready['case_relative_phase'] + '.time-control'
            if argv[argv.index(sidecar)+1:] != ['--ack-socket', directory+'/ack.sock',
                    '--output', directory+'/coordinator.json', '--session-id',
                    str(ready['network']['session_id']), '--execution-profile',
                    ready['network']['execution_profile']]:
                raise RuntimeError('Unexpected EXP-08 time controller')
            repo = Path(__file__).resolve().parents[3]
            source = ready['exp08_stop']['sidecar']
            if hashlib.sha256((repo/source).read_bytes()).hexdigest() != ready['exp02']['source_bindings'][source]:
                raise RuntimeError('Changed EXP-08 time controller')
            pos = argv.index('--chdir')
            argv[pos:pos] = ['--ro-bind', str(repo/source), sidecar]
"""
    text = shim.read_text()
    if text.count(site) != 1:
        raise ValueError('Unexpected EXP-02 boot shim')
    shim.write_text(text.replace(site,mount+site))
    return runner,shims


def prepare(task,spec,*,successor=None):
    check(task,spec)
    predecessor()
    save = run.save
    def seal(path,value):
        if path.parent in (task/'workorders',task/'prepared'):
            item = value if path.parent == task/'workorders' else value['ready']
            item['exp08_stop'] = dict(sidecar=run.relative(task/'time_controller.py'),
                    replaces_unrun=PRIOR.name, prior_index=item['exp08']['index']+6,
                    retained_failure=run.relative(PROOF))
            if 'ready' in value:
                binding = run.file_bindings([task/'time_controller.py'])
                item['exp02']['source_bindings'].update(binding)
                item['coordination_variant']['source_sha256'].update(binding)
        save(path,value)
    with patch.object(run,'save',seal):
        ns.prepare(task,spec,successor=successor)


def check(task,spec):
    if task.name != NAME or spec != plan.manifest(NAME,'pilot',FIRST):
        raise ValueError('Only the registered six ring pilot slots may continue')
    return spec


def execute(task,spec,slot):
    invoke,record = batch.base.invoke,batch.base.record
    def resumed(cmd,log):
        if cmd[2:4] == ['-m','tools.exp08.audit']:
            cmd = ['bash','net01/ros-python.sh','-m','tools.exp08.batch_resume','--evaluate',cmd[4]]
        invoke(cmd,log)
    def witnessed(task,slot,state,**fields):
        if state == 'AUDITED':
            final = read(task/(slot['identity']+'.time-control')/'coordinator.json')['final']
            if (final['session_id'] != slot['session']
                    or final.get('exp08_stop_revision') != 't98-spin-exit-v1'):
                raise ValueError('Missing task-owned time controller witness')
            fields.update(stop_revision=final['exp08_stop_revision'],
                          retired=final['attempt_entry_barrier'].get('retired'))
        return record(task,slot,state,**fields)
    with patch.multiple(batch.base,invoke=resumed,record=witnessed):
        ns.execute(task,spec,slot)


@contextmanager
def version():
    with (patch.dict(ns.DEFAULTS,{NAME:('pilot',FIRST)},clear=True), ns.version(),
          patch.object(plan,'PILOT',RING), patch.object(batch.t98,'runner_overlay',overlay),
          patch.multiple(batch,shared_sources=sources,prepare_task=prepare,
                         execute=execute,check_manifest=check)):
        yield


if __name__=='__main__':
    with version():
        if sys.argv[1:2]==['--evaluate']:
            from . import audit
            audit.main()
        else:
            batch.main()
