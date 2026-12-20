"""Three Waffle configurations on ten maps. Only the run subcommand starts Gazebo."""
from pathlib import Path
import random
import sys
from unittest.mock import patch

from tools.tb_compare import batch as base, prepare as orders
from tools.tb_compare.batch import REPO, active_slot, invoke as original_invoke, lines, read, run
from tools.tb_compare.prepare import sources as original_sources

ARMS = ('f0a0', 'f1a1', 'f1a2')
ORDERS = ('012', '021', '120', '210', '201', '102')
MAPS = 'oxhbdszwpr'
ROUNDS = ('ozdxwhpsbr', 'xwhpsbrozd', 'psbrozdxwh', 'sdhbox')
NATIVE = {**base.NETWORK_SEEDS, **dict.fromkeys('oxhbds', 2026124100)}
BLOCKS = {f'{key}{n}' for n, keys in enumerate(ROUNDS, 1) for key in keys}


def condition(identity):
    arm = identity[2:].removesuffix('r')
    if identity[:2] not in BLOCKS or arm not in ARMS:
        raise ValueError(f'Unregistered final comparison identity: {identity}')
    return dict(reference=identity[0], frontier_variant=arm[:2].upper(),
                assignment_variant=arm[2:].upper(), coordination_variant='C0')


def schedule(name):
    seeds = iter(random.Random(2026121601).sample(range(1, 2**31), len(BLOCKS)))
    slots = []
    for n, (keys, shift) in enumerate(zip(ROUNDS, (0, 2, 4, 1), strict=True), 1):
        for key in keys:
            order = ORDERS[(MAPS.index(key) + shift) % len(ORDERS)]
            seed = next(seeds)
            for digit in order:
                identity = f'{key}{n}{ARMS[int(digit)]}'
                index = len(slots) + 1
                # Keep a disjoint +100 range for one pre-autonomy successor.
                session = 2026129000 + index + (100 if index > 100 else 0)
                slots.append(dict(index=index, round=n, block=identity[:2], identity=identity,
                                  session=session, physics_seed=seed, network_seed=NATIVE[key],
                                  **condition(identity)))
    return dict(task=name, window_g=[20, 140], slots=slots)


def plan(task, manifest):
    from tools.tb_final.maps import qualify

    task.mkdir()
    run.save(task/'plan.json', manifest)
    for key in MAPS:
        qualify(key, task/'fixtures')
    (task/'observe').mkdir()
    command = ['bash', 'net01/ros-python.sh', '/mnt/tools/exp02/native_contacts.py',
               '--output', '/mnt/' + run.relative(task/'observe/build-placeholder.jsonl'), '--build-only']
    if manifest.get('native_contact_backend') == 'gazebo-contact-manager-v1':
        command.extend(['--world-plugin', '--server-stop'])
    original_invoke(command, task/'build.log')


def sources(config):
    from tools.tb_final.maps import NEW

    code = Path(__file__).resolve().parent
    paths = original_sources(config) + [Path(base.__file__).resolve(), code/'batch.py',
                                        code/'audit.py', code/'maps.py']
    key = config['reference']
    if key in NEW:
        paths.append(REPO/'inputs/scenes/tb-final'/f'{NEW[key][0]}.json')
    return paths


def invoke(command, log):
    # The shared runner invokes its original four-map audit in a fresh process.
    if command[2] == 'tools/tb_compare/audit.py':
        command = [*command[:2], '-m', 'tools.tb_final.audit', *command[3:]]
    original_invoke(command, log)


def main():
    if '--task' not in sys.argv:
        sys.argv[1:1] = ['--task', 'tbfinal16']
    # Keep tb_compare's session, plan-prefix, post-exit and retry checks.
    with patch.multiple(orders, condition=condition, sources=sources), \
            patch.multiple(base, schedule=schedule, plan=plan, invoke=invoke):
        base.main()


if __name__ == '__main__':
    main()
