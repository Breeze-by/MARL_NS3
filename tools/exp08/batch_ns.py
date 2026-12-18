"""EXP-08 v2: exact ROS time at the permit wire. Only run starts a simulation.

All EXP-08 v1 files remain untouched. Primary and replacement work orders
bind their actual shim, original module, patch, derived module and protocol.
"""
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
from unittest.mock import patch

from tools.exp08 import batch
from tools.exp08.batch import CODE, REPO, RUNS, read, run

CLOCK = 'exact-ros-ns-v2'
SCOPE = 'permit_issue_request_expiry'
PATCH = CODE/'coordinator_clock.patch'
ORIGINAL = CODE/'coordinator.py'
SOURCE = Path(__file__).resolve()
OLD = RUNS/'tb8pil18'
DEFAULTS = dict(tb8pns18=('pilot',2026135101),tb8xns18=('pressure',2026136101),tb8mns18=('formal',2026137101))
base_sources = batch.shared_sources
base_overlay = batch.t98.runner_overlay
base_gate = batch.pilot_gate
base_prepare = batch.prepare_task
base_execute = batch.execute


def clock(task):
    return dict(id=CLOCK,scope=SCOPE,runner=run.relative(task/'clock-coordinator.py'))


def version_sources():
    return [*base_sources(),SOURCE,PATCH,OLD/'progress.jsonl']


def overlay(task):
    runner,shims = base_overlay(task)
    if run.digest(ORIGINAL)!=read(OLD/'prepared/d1f1a1c1.json')['ready']['exp02']['source_bindings'][run.relative(ORIGINAL)]:
        raise ValueError('Original EXP-08 coordinator changed since v1')
    new = task/'clock-coordinator.py'
    with PATCH.open('rb') as changes:
        subprocess.run(['patch','--batch','--fuzz=0','-o',new,ORIGINAL],stdin=changes,cwd=REPO,check=True)
    new.chmod(0o444)
    # The original task bwrap verifies the artifacts on the host before bind.
    bwrap = task/'shim/bwrap'
    text = bwrap.read_text()
    site = "            shim = '/mnt/'"
    if text.count(site)!=1:
        raise ValueError('Unexpected task bwrap')
    mount = """            if ready['exp05_maps']['coordination_variant'] in ('C1','C2'):
                offset = argv.index('--chdir')
                argv[offset:offset] = ['--ro-bind', str(repo / ready['exp08_clock']['runner']),
                                       '/mnt/tools/exp08/coordinator.py']
"""
    bwrap.write_text(text.replace(site,mount+site))
    return runner,shims


def prepare(task,plan,*,successor=None):
    if task.name not in DEFAULTS or DEFAULTS[task.name] != (plan['stage'],plan['first_session']):
        raise ValueError('Unregistered EXP-08 v2 batch or session')
    prior = batch.progress(OLD)
    if [(e['identity'],e['state']) for e in prior] != [(n,'AUDITED') for n in
            ('d1f1a1c0','d1f1a1c1','d1f1a2c2')]:
        raise ValueError('Unexpected v1 pilot prefix')
    save=run.save

    def seal(path,value):
        if path==task/'plan.json':
            save(task/'clock-protocol.json',dict(clock(task),stage=plan['stage'],task=task.name,
                 superseded_pilot=OLD.name,v1_retained=[e['identity'] for e in prior],v1_unrun=9,
                 scope_note='The three earlier runs are engineering evidence only. No v1 slots enter v2.',
                 unchanged_C0=True,installer_receipt='exp08_installed',terminal_receipt='exp08_closed'))
            (task/'clock-protocol.json').chmod(0o444)
        if path.parent==task/'workorders':
            value['exp08_clock']=clock(task)
        if path.parent==task/'prepared':
            ready=value['ready']
            ready['exp08_clock']=clock(task)
            extra=run.file_bindings([task/'clock-protocol.json',task/'clock-coordinator.py'])
            ready['exp02']['source_bindings'].update(extra)
            ready['coordination_variant']['source_sha256'].update(extra)
        save(path,value)
    with patch.object(run,'save',seal):
        base_prepare(task,plan,successor=successor)


def check_clock(task,slot,ready):
    order=read(REPO/ready['exp02']['workorder'])
    contract=clock(task)
    paths=(ORIGINAL,PATCH,SOURCE,task/'clock-protocol.json',task/'clock-coordinator.py',task/'shim/bwrap')
    if (ready['exp08_clock']!=contract or order['exp08_clock']!=contract
            or ready['network']['session_id']!=slot['session'] or ready['exp05_maps']['coordination_variant']!=slot['coordination_variant']
            or not all(ready['exp02']['source_bindings'][run.relative(p)]==
                       ready['coordination_variant']['source_sha256'][run.relative(p)] for p in paths)):
        raise ValueError('Inconsistent permit clock or missing binding')


def clock_evidence(slot,installed,closed):
    """No observation of a grant is required. The instantiated clock must be genuine."""
    if slot['coordination_variant']=='C0':
        if installed or closed:
            raise ValueError('Unexpected dynamic coordinator in C0')
        return dict(clock_revision='C0-original')
    start, = installed
    end, = closed
    if (start['clock_revision']!=CLOCK or start['clock_scope']!=SCOPE
            or any((r['session_id'],r['coordination_variant'])!=(slot['session'],slot['coordination_variant'])
                   for r in (start,end)) or not 0<=end['normalized_issue_epochs']<=end['permit_epochs']
            or end['permit_epochs']<=0):
        raise ValueError('Missing or incompatible permit clock witness')
    return dict(clock_revision=CLOCK,permit_epochs=end['permit_epochs'],
                normalized_issue_epochs=end['normalized_issue_epochs'])


def execute(task,plan,slot):
    if task.name not in DEFAULTS:
        raise ValueError('Cannot resume a retired or unknown batch')
    name=slot['identity']
    check_clock(task,slot,read(task/'prepared'/f'{name}.json')['ready'])
    record = batch.base.record

    def witnessed(task,slot,state,**fields):
        if state=='AUDITED':
            installed,closed = [],[]
            with (task/name/'controller/allocation-events.jsonl').open() as stream:
                for line in stream:
                    if line.startswith('{"kind": "exp08_installed"'):
                        installed.append(json.loads(line))
                    elif line.startswith('{"kind": "exp08_closed"'):
                        closed.append(json.loads(line))
            fields.update(clock_evidence(slot,installed,closed))
        return record(task,slot,state,**fields)
    with patch.object(batch.base,'record',witnessed):
        return base_execute(task,plan,slot)


def gate(witnesses):
    if not witnesses or witnesses[0]!='tb8pns18' or any(w!='tb8xns18' for w in witnesses[1:]):
        raise ValueError('Formal v2 requires the original complete v2 pilot; no v1 substitution')
    for name in witnesses:
        task=RUNS/name
        plan=read(task/'plan.json')
        for entry,row in zip(plan['slots'],batch.progress(task),strict=True):
            slot=batch.base.active_slot(task,entry)
            check_clock(task,slot,read(task/'ready'/f"{slot['identity']}.json"))
            expected = 'C0-original' if slot['coordination_variant']=='C0' else CLOCK
            if row.get('clock_revision')!=expected:
                raise ValueError('No physical v2 clock receipt')
    return base_gate(witnesses)


@contextmanager
def version():
    with (patch.dict(batch.DEFAULTS,DEFAULTS),
          patch.object(batch.t98,'runner_overlay',overlay),
          patch.multiple(batch,shared_sources=version_sources,pilot_gate=gate,
                         prepare_task=prepare,execute=execute)):
        yield


if __name__=='__main__':
    with version():
        batch.main()
