"""Four preregistered EXP-08 ring pressure slots, separate from both pilot and formal."""
from contextlib import contextmanager
from pathlib import Path
import random
from unittest.mock import patch

from . import batch, batch_ns as ns, batch_resume as resume, plan
from .batch import REPO, RUNS, read, run

NAME = 'tb8xst18'
FIRST = 2026139101
REGISTRATION = REPO/'results/exploration-exp08/pressure-plan.json'
REFERENCE = RUNS/resume.NAME


def schedule():
    seeds = random.Random(2026121808).sample(range(1,2**31),19)
    if seeds[:17] != plan.SEEDS:
        raise ValueError('The original EXP-08 seed draw changed')
    return plan.manifest(NAME,'pressure',FIRST,pressure=[
        ('r4','EF',seeds[17]), ('r5','FE',seeds[18])])


def check(task,spec):
    if task.name != NAME or spec != schedule() or spec != read(REGISTRATION):
        raise ValueError('Only the registered four EXP-08 pressure slots may run')
    return spec


def new_plan(task,args):
    if (args.stage not in (None,'pressure') or args.first_session not in (None,FIRST)
            or args.block or args.pilot or args.supplement):
        raise ValueError('Pressure blocks and sessions are fixed by registration')
    return check(task,schedule())


def sources():
    return [*resume.sources(),Path(__file__).resolve(),REGISTRATION]


def prepare(task,spec,*,successor=None):
    check(task,spec)
    # Both arms share the same original F1+A2 runtime and the same two patches.
    ready = read(REFERENCE/'ready/r1f1a2c2.json')
    original = run.file_bindings(batch.t98_sources(spec['slots'][0]) + resume.sources())
    if not original.items() <= ready['exp02']['source_bindings'].items():
        raise ValueError('Ring pilot runtime or audit changed')
    save = run.save
    def seal(path,value):
        if path.parent in (task/'workorders',task/'prepared'):
            item = value if path.parent == task/'workorders' else value['ready']
            item['exp08_stop'] = dict(sidecar=run.relative(task/'time_controller.py'),
                                      pressure_registration=run.relative(REGISTRATION))
            if 'ready' in value:
                binding = run.file_bindings([task/'time_controller.py'])
                item['exp02']['source_bindings'].update(binding)
                item['coordination_variant']['source_sha256'].update(binding)
        save(path,value)
    with patch.object(run,'save',seal):
        ns.prepare(task,spec,successor=successor)


@contextmanager
def version():
    # The original pressure manifest works in batch_resume --evaluate without
    # overriding the pilot slots. Reuse its exact runtime and receipt checks.
    with (patch.dict(ns.DEFAULTS,{NAME:('pressure',FIRST)},clear=True),ns.version(),
          patch.object(batch.t98,'runner_overlay',resume.overlay),
          patch.multiple(batch,new_plan=new_plan,check_manifest=check,shared_sources=sources,
                         prepare_task=prepare,execute=resume.execute)):
        yield


if __name__=='__main__':
    with version():
        batch.main()
