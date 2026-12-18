"""Continue only the unrun r5 pressure pair after review of the preserved r4 failure."""
from contextlib import contextmanager
import json
from pathlib import Path
from unittest.mock import patch

from . import batch, batch_pressure as pressure, plan
from .batch import RUNS, read, run

NAME = 'tb8xsr18'
FIRST = 2026140101
PRIOR = RUNS/pressure.NAME
ORIGINAL = pressure.schedule()
FAILED = 'r4f1a2c2'
PROOF = PRIOR/'post-exit'/FAILED/'proof.json'
HOST = PRIOR/f'{FAILED}.host-exit.json'
RESULT = PRIOR/FAILED/'result.json'
base_sources = pressure.sources


def schedule():
    return plan.manifest(NAME,'pressure',FIRST,pressure=ORIGINAL['pressure'][1:])


def check(task,spec):
    if (task.name != NAME or spec != schedule() or read(pressure.REGISTRATION) != ORIGINAL
            or read(PRIOR/'plan.json') != ORIGINAL):
        raise ValueError('Only the original r5 pressure pair may continue')
    first,failed = ORIGINAL['slots'][:2]
    row, = batch.progress(PRIOR)
    events = batch.base.lines(PRIOR/'execution.jsonl')
    if (row['identity'] != first['identity'] or row['session'] != first['session']
            or row['state'] != 'AUDITED' or row['review_gap'] or row['positive_contact']
            or {e['slot'] for e in events} != {first['identity'],FAILED}
            or events[-1]['slot'] != FAILED or events[-1]['state'] != 'STOPPED_WITH_CLOSURE'
            or events[-1]['host_returncode'] != 1 or events[-1]['proof'] != run.relative(PROOF)):
        raise ValueError('Unexpected pressure prefix or active attempt')
    proof = read(PROOF)
    run.run_batch.verify_post_exit(proof,read(PRIOR/'prepared'/f'{FAILED}.json')['slot'])
    final = read(HOST)['controlled_time']['coordinator_final']
    if (failed['identity'] != FAILED or not read(RESULT)['smoke_started']
            or proof['original_end_reason'] != 'fatal_error' or proof['engineering_checks']['clock']
            or final['session_id'] != failed['session']
            or not final['failure'].startswith('guard:')
            or json.loads(final['failure'][6:]) != dict(session_id=failed['session'],
                    robot='tb1',reason='exp03_h11:driver_stop_unverified')):
        raise ValueError('Missing original r4 C2 guard failure')
    return spec


def sources():
    return [*base_sources(),Path(__file__).resolve(),PRIOR/'plan.json',
            PRIOR/'progress.jsonl',PRIOR/'execution.jsonl',PROOF,HOST,RESULT]


@contextmanager
def version():
    with (patch.multiple(pressure,NAME=NAME,FIRST=FIRST,schedule=schedule,
                         check=check,sources=sources), pressure.version()):
        yield


if __name__=='__main__':
    with version():
        batch.main()
