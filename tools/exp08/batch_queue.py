"""Only the last unrun pressure arm, with a separately witnessed relay journal."""
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
from unittest.mock import patch

from . import batch, batch_pressure as pressure, batch_pressure_resume as previous
from . import batch_resume as resume, plan
from .batch import CODE, REPO, RUNS, read, run

NAME = 'tb8xq18'
FIRST = 2026141101
PRIOR = RUNS/previous.NAME
FAILED = 'r5f1a2c2'
PROOF = PRIOR/'post-exit'/FAILED/'proof.json'
HOST = PRIOR/f'{FAILED}.host-exit.json'
RESULT = PRIOR/FAILED/'result.json'
RELAY = CODE.parent/'exp03/exploration_relay.py'
PATCH = CODE/'relay_journal.patch'
REVISION = 'fifo-writer-v1'
base_prepare = pressure.prepare


def schedule():
    block,arms,seed = previous.schedule()['pressure'][0]
    return plan.manifest(NAME,'pressure',FIRST,pressure=[(block,arms[1:],seed)])


def check(task,spec):
    prior = previous.check(PRIOR,read(PRIOR/'plan.json'))
    events = batch.base.lines(PRIOR/'execution.jsonl')
    if (task.name != NAME or spec != schedule() or batch.progress(PRIOR)
            or {e['slot'] for e in events} != {FAILED}
            or events[-1]['state'] != 'STOPPED_WITH_CLOSURE'
            or events[-1]['host_returncode'] != 1 or events[-1]['proof'] != run.relative(PROOF)):
        raise ValueError('Only the unrun r5 C1 pressure slot may continue')
    proof = read(PROOF)
    run.run_batch.verify_post_exit(proof,read(PRIOR/'prepared'/f'{FAILED}.json')['slot'])
    final = read(HOST)['controlled_time']['coordinator_final']
    session = prior['slots'][0]['session']
    if (prior['slots'][0]['identity'] != FAILED or not read(RESULT)['smoke_started']
            or proof['original_end_reason'] != 'fatal_error' or proof['engineering_checks']['clock']
            or final['session_id'] != session or not final['failure'].startswith('guard:')
            or json.loads(final['failure'][6:]) != dict(session_id=session,robot='tb3',
                                                       reason='exp03_h11:driver_motion_unverified')):
        raise ValueError('Missing original r5 C2 guard failure')
    return spec


def sources():
    return [*previous.sources(),Path(__file__).resolve(),PRIOR/'plan.json',
            PRIOR/'execution.jsonl',PROOF,HOST,RESULT,PATCH,CODE/'relay_journal.py']


def overlay(task):
    runner,shims = resume.overlay(task)
    relay = task/'exploration_relay.py'
    with PATCH.open('rb') as stream:
        subprocess.run(['patch','--batch','--fuzz=0','-o',relay,RELAY],
                       stdin=stream,cwd=REPO,check=True)
    relay.chmod(0o444)
    shim = task/'shim/bwrap'
    text = shim.read_text()
    site = "            shim = '/mnt/'"
    mount = """            pos = argv.index('--chdir')
            argv[pos:pos] = ['--ro-bind', str(repo / ready['exp08_journal']['relay']),
                             '/mnt/tools/exp03/exploration_relay.py']
"""
    if text.count(site) != 1:
        raise ValueError('Unexpected EXP-08 boot shim')
    shim.write_text(text.replace(site,mount+site))
    return runner,shims


def prepare(task,spec,*,successor=None):
    save = run.save
    def seal(path,value):
        if path.parent in (task/'workorders',task/'prepared'):
            item = value if path.parent == task/'workorders' else value['ready']
            relay = task/'exploration_relay.py'
            item['exp08_journal'] = dict(revision=REVISION,relay=run.relative(relay))
            if 'ready' in value:
                binding = run.file_bindings([relay])
                item['exp02']['source_bindings'].update(binding)
                item['coordination_variant']['source_sha256'].update(binding)
        save(path,value)
    with patch.object(run,'save',seal):
        base_prepare(task,spec,successor=successor)


def journal_evidence(case,session,counts):
    # The existing independent relay audit checks every row, including the only
    # start/end pair, run ID and session. Tie its counts to the final flush.
    with (case/'exp08-relay.jsonl').open() as stream:
        first = last = next(stream)
        for last in stream:
            pass
    saved = read(case/'exp08-relay-saved.json')
    if (any(json.loads(line).get('journal_revision') != REVISION for line in (first,last))
            or saved != dict(journal_revision=REVISION,session_id=session,
                             run_id=case.name,rows=sum(counts.values()))):
        raise ValueError('Missing or inconsistent relay journal receipt')
    return dict(journal_revision=REVISION,journal_rows=saved['rows'])


def execute(task,spec,slot):
    record = batch.base.record
    def witnessed(task,slot,state,**fields):
        if state == 'AUDITED':
            relay = read(REPO/fields['audit'])['passage']['relay']
            fields.update(journal_evidence(task/slot['identity'],slot['session'],relay['counts']))
        return record(task,slot,state,**fields)
    with patch.object(batch.base,'record',witnessed):
        resume.execute(task,spec,slot)


@contextmanager
def version():
    with (patch.multiple(pressure,NAME=NAME,FIRST=FIRST,schedule=schedule,
                         check=check,sources=sources,prepare=prepare), pressure.version(),
          patch.object(batch.t98,'runner_overlay',overlay), patch.object(batch,'execute',execute)):
        yield


if __name__=='__main__':
    with version():
        batch.main()
