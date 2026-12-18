"""EXP-08 preregistered Waffle pilot and formal assignments. No process launch."""
from pathlib import Path
import random
import re

from tools.tb_final.batch import NATIVE
from .explore_config import BUDGET, VERSION, HQ, LAUNCHER

PROTOCOL = 'waffle-coordination-v1'
ARMS = dict(zip('ABCDEF', ('a1c0','a1c1','a1c2','a2c0','a2c1','a2c2')))
SEEDS = random.Random(2026121808).sample(range(1, 2**31), 17)
PILOT = (('d1', 'ABFCED', SEEDS[15]), ('r1', 'DECFBA', SEEDS[16]))
FORMAL = tuple(zip(
    'd1 r1 o1 h1 r2 o2 h2 d2 o3 h3 d3 r3'.split(),
    'ABFCED BCADFE CDBEAF DECFBA DECFBA EFDACB FAEBDC CDBEAF ABFCED BCADFE EFDACB FAEBDC'.split(),
    SEEDS[:12], strict=True))
DEFAULTS = {'tb8pil18':('pilot', 2026131101), 'tb8main18':('formal', 2026133101)}


def condition(identity):
    if not re.fullmatch('[a-z][1-9]f1a[12]c[012]r?', identity) or identity[0] not in NATIVE:
        raise ValueError(f'Invalid EXP-08 exploration identity {identity}')
    return dict(reference=identity[0], frontier_variant='F1',
                assignment_variant=identity[4:6].upper(),
                coordination_variant=identity[6:8].upper())


def manifest(name, stage, first_session, *, pressure=(), witnesses=()):
    """Physical RNG is shared within a block. Every arm has a unique session."""
    if not re.fullmatch('tb8[a-z0-9-]{1,9}',name):
        raise ValueError('EXP-08 task names must begin with tb8 and have 4–12 characters')
    if name in DEFAULTS and DEFAULTS[name] != (stage, first_session):
        raise ValueError('Registered task, batch and session range disagree')
    if (stage == 'formal') != bool(witnesses):
        raise ValueError('Formal dispatch must cite the pilot. Pilot tasks have no predecessor')
    if stage == 'pressure':
        # Extra pressure runs are separate observations, never missing formal arms.
        blocks = [(key, letters, int(seed)) for key, letters, seed in pressure]
        if not blocks or len({b[0] for b in blocks}) != len(blocks):
            raise ValueError('Pressure pilot needs explicit distinct map/block IDs')
    elif stage in ('formal','pilot') and not pressure:
        blocks = FORMAL if stage == 'formal' else PILOT
    else:
        raise ValueError('Unexpected pressure data or unknown stage')
    slots = []
    for block, order, seed in blocks:
        if (not 0 < seed < 2**31 or not re.fullmatch('[a-z][1-9]',block) or block[0] not in NATIVE
                or not order or not set(order) <= ARMS.keys()
                or len(set(order)) != len(order)):
            raise ValueError('Invalid seed or arm sequence')
        for letter in order:
            identity = block + 'f1' + ARMS[letter]
            index = len(slots)+1
            session = first_session + index - 1
            slots.append(dict(index=index, block=block, arm=letter, identity=identity, session=session,
                              physics_seed=seed, network_seed=NATIVE[block[0]], **condition(identity)))
    if len(slots)>100 or not 0 < first_session or slots[-1]['session'] + 100 >= 2**32:
        raise ValueError('EXP-08 primary and successor session IDs must fit a uint32')
    return dict(task=name, stage=stage, protocol=PROTOCOL, first_session=first_session,
                window_g=[20,140], slots=slots, witnesses=list(witnesses),
                pressure=[list(b) for b in blocks] if stage=='pressure' else [])


def check_manifest(task, plan):
    expected = manifest(Path(task).name, plan['stage'], plan['first_session'],
                        pressure=plan['pressure'], witnesses=plan['witnesses'])
    if plan != expected:
        raise ValueError('Schedule no longer matches the EXP-08 experiment')
    return plan


def metadata(plan, slot):
    return dict(id=plan['protocol'], stage=plan['stage'], arm=slot['arm'],
                index=slot['index'], block=slot['block'],
                coordination_revision=VERSION if slot['coordination_variant']!='C0' else None,
                solver_budget=BUDGET if slot['coordination_variant']!='C0' else None)


def selected_entries(slot):
    if slot['coordination_variant'] == 'C0':
        return ('tools/tb_compare/hq.py','net01/navigation_stage/continuous_slam_launch.py')
    return (HQ,LAUNCHER)
