"""Run the fixed Waffle passage comparison serially. Only 'run' launches vehicles."""
import argparse
from contextlib import ExitStack
import fcntl
import json
from pathlib import Path
import random
import re
import shutil
import signal
import sys
from unittest.mock import patch

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
sys.path[:0] = [str(ROOT), str(CODE.parent/'exp03')]
from net01.cli_daemon_cleanup import recorded_pids
from tools.exp03 import prepare as lease
from tools.tb_compare.batch import invoke, lines, record, states
from tools.tb_passage.workorder import FIXTURES, SOURCE, build

run = lease.run
read = run.post_case.read
TASK = ROOT/'local-runs/tbpass15'
ENTRIES = {'NR':'tools/exp02/region_goal_bootstrap.py',
           'C1':'tools/exp03/resource_bootstrap.py', 'C2':'tools/exp03/resource_bootstrap.py'}


def schedule(task=TASK, session_base=2026128300):
    seeds = random.Random(2026121505).sample(range(1, 2**31), 6)
    orders = ('nab','ban','abn','nba','bna','anb')
    slots = []
    for i, (seed, order) in enumerate(zip(seeds,orders,strict=True)):
        scenario = ('S01','S02')[i % 2]
        block = 'in'[i % 2]+str(i//2+1)
        native = (818420037,1961763301)[i % 2]
        for code in order:
            j = len(slots)+1
            slots.append(dict(index=j, block=block, identity=block+code, scenario=scenario,
                              variant={'n':'NR','a':'C1','b':'C2'}[code], session=session_base+j,
                              physics_seed=seed, network_seed=native))
    return dict(task=task.name, window_g=[20,140], slots=slots)


def slot_for(task, name):
    base = name.removesuffix('r')
    slot, = [s for s in read(task/'plan.json')['slots'] if s['identity'] == base]
    if name == base:
        return slot
    successor = read(task/f'{name}.retry.json')
    if successor != dict(slot,identity=name,session=slot['session']+100):
        raise ValueError(f'{name}: startup successor differs from its original condition')
    return successor


def active(task, slot):
    name = slot['identity']+'r'
    return slot_for(task,name) if (task/f'{name}.retry.json').exists() else slot


def plan(task, manifest):
    (task/'inputs').mkdir()
    (task/'observe').mkdir()
    run.save(task/'plan.json',manifest)
    for scenario in FIXTURES:
        for variant in ENTRIES:
            run.save(task/'inputs'/f'{scenario}-{variant}.json',build(scenario,variant))


def prepare(task, slot):
    name, scenario, variant = slot['identity'], slot['scenario'], slot['variant']
    source = FIXTURES[scenario]
    scene = SOURCE/'scenes'/f'{source}.json'
    original = SOURCE/'workorders'/f'{source}.json'
    template = task/'inputs'/f'{scenario}-{variant}.json'
    if slot_for(task,name) != slot or read(template) != build(scenario,variant):
        raise ValueError(f'{name}: changed schedule or discrete plan')
    args = argparse.Namespace(task=task.name, identity=name, session=slot['session'], scene=scene,
                              workorder=template, physics_seed=slot['physics_seed'],
                              native_seed=slot['network_seed'], native_contacts=True)
    scripts = [CODE/f'{stem}.py' for stem in ('batch','workorder','audit')]
    scripts += [CODE.parent/path for path in ('exp02/analyze.py','exp03/analyze.py',
                                             'tb_compare/batch.py','tb_compare/audit.py')]
    inputs = [task/'plan.json', scene, original, template, SOURCE/'ready'/f'{source}.json',
              SOURCE/source/'loaded-driver.json']
    if name.endswith('r'):
        inputs.append(task/f'{name}.retry.json')
    bindings = run.file_bindings(scripts+inputs)
    save = run.save

    def seal(path, value):
        if path == task/'prepared'/f'{name}.json':
            ready = value['ready']
            coord = ready['coordination_variant']
            expected = dict(physics_seed=slot['physics_seed'],network_seed=slot['network_seed'],native_rng_run=1)
            if (read(ROOT/ready['scene_relative_phase']) != dict(read(scene), physics_seed=slot['physics_seed'])
                    or ready['fixed_seeds'] != expected or coord['hq_bootstrap'] != ENTRIES[variant]
                    or ready.get('exp03',{}).get('variant','NR') != variant):
                raise ValueError(f'{name}: wrong scene, seed, dispatcher or algorithm')
            ready['tb_passage'] = slot
            ready['exp02']['phase'] = 'tb_passage'
            ready['purpose'] = f'Waffle ROS-direct {scenario} fixed-task passage, {variant}'
            ready['formal_checkpoint']['scope'] = ready['purpose']
            ready['exp02']['source_bindings'].update(bindings)
            coord['source_sha256'].update(bindings)
            for key in ready['exp02']['source_bindings']:
                if key.startswith('tools/'):
                    dest = task/f'{name}-src'/key
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(ROOT/key,dest)
        save(path,value)

    with patch.object(run,'save',seal):
        if variant == 'NR':
            run.prepare(args,task)
        else:
            lease.prepare(args)


def seal_all(task, manifest):
    listener = task/'observe/.exp02-native-contacts'
    if not listener.exists():
        invoke(['bash','net01/ros-python.sh','/mnt/tools/exp02/native_contacts.py',
                '--output','/mnt/'+run.relative(task/'observe/build-placeholder.jsonl'),'--build-only'],
               task/'build.log')
    prior = read(SOURCE/'ready/i2.json')['exp02']['source_bindings']
    for path in (run.CODE/'native_contacts.cc',run.CODE/'native_contacts.py'):
        if run.digest(path) != prior[run.relative(path)]:
            raise ValueError(f'Changed EXP-02 observer source: {path}')
    if run.digest(listener) != prior[run.relative(SOURCE/'observe'/listener.name)]:
        raise ValueError('New observer differs from the historical EXP-03 listener')
    for slot in manifest['slots']:
        slot = active(task,slot)
        if not (task/'prepared'/(slot['identity']+'.json')).exists():
            prepare(task,slot)


def review(task, slot, args):
    name = slot['identity']
    events = states(task,name)
    if (name != args.identity or not args.reason.strip() or not events
            or events[-1]['state'] not in ('UNQUALIFIED_PRESERVED','STOPPED_WITH_CLOSURE')):
        raise ValueError('Only the current failed attempt can be reviewed')
    host = read(task/f'{name}.host-exit.json')
    start, = [r for r in events if r['state']=='HOST_STARTED']
    pids = set(recorded_pids(task/name))
    pids.update(start[k] for k in ('pid','observer_pid','native_observer_pid'))
    cleanup = host['cli_daemon_cleanup']
    if (not host['end_utc'] or host['controlled_time']['remaining_owned_groups']
            or not cleanup['cleanup_pass'] or not cleanup['all_recorded_pids_gone']
            or not any(e['state']=='HOST_EXITED' for e in events)
            or any(Path(f'/proc/{p}').exists() for p in pids)):
        raise RuntimeError('Original ownership or exit not closed')
    if args.action == 'review-skip':
        return record(task,slot,'REVIEWED_SKIP',reason=args.reason,original_state=events[-1]['state'])
    result = read(task/name/'result.json')
    if name.endswith('r') or result['smoke_started'] is not False or result.get('autonomy_start_sim') is not None:
        raise ValueError('Only one successor is allowed, and only before autonomy')
    successor = dict(slot,identity=name+'r',session=slot['session']+100)
    run.save(task/f'{name}r.retry.json',successor)
    run.run_batch.append(task/'reviews.jsonl',name,'STARTUP_FAILURE',reason=args.reason,
                         original_state=events[-1]['state'],successor=successor['identity'])
    prepare(task, successor)


def execute(task, slot):
    name = slot['identity']
    sealed = read(task/'prepared'/f'{name}.json')
    if sealed['ready']['tb_passage'] != slot or sealed['slot']['session_id'] != slot['session']:
        raise ValueError(f'{name}: sealed slot differs from schedule')
    events = states(task,name)
    if not events:
        invoke([sys.executable,'-B','tools/exp02/run.py','--task',task.name,'run',name], task/f'{name}.run.log')
        events = states(task,name)
    if events[-1]['state'] != 'QUALIFIED_WINDOW':
        raise RuntimeError(f'{name}: retained for review')
    audit = task/'audit'/f'{name}.json'
    if not audit.exists():
        invoke([sys.executable,'-B','-m','tools.tb_passage.audit',run.relative(task/name)], task/f'{name}.audit.log')
    data = read(audit)
    if not data['full_window'] or any(data[k] != slot[k] for k in (
            'identity','session','scenario','variant','physics_seed','network_seed')):
        raise ValueError(f'{name}: incomplete window or audit identity mismatch')
    fields = ('success_count','goal_count','completion_s','overlap_s','positive_contact','ros_qualified',
              'native_qualified','lease_verified','passage_complete')
    record(task,slot,'AUDITED',audit=run.relative(audit),**{k:data[k] for k in fields})
    if data['positive_contact'] or (slot['variant'] != 'NR' and not data['lease_verified']):
        raise RuntimeError(f'{name}: contact or lease outcome requires review')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',default=TASK.name)
    parser.add_argument('--session-base',type=int,default=2026128300)
    actions = parser.add_subparsers(dest='action',required=True)
    for action in ('preview','plan','seal'):
        actions.add_parser(action)
    actions.add_parser('run').add_argument('--limit',type=int,default=1)
    for action in ('retry','review-skip'):
        review_parser = actions.add_parser(action)
        review_parser.add_argument('identity')
        review_parser.add_argument('--reason',required=True)
    args = parser.parse_args()
    if not re.fullmatch('tb[a-z0-9-]{1,10}',args.task) or args.session_base <= 0:
        parser.error('Use a short tb task name and a positive session base')
    task = ROOT/'local-runs'/args.task
    manifest = schedule(task,args.session_base)
    if args.action == 'preview':
        return print(json.dumps(manifest,indent=2))
    if args.action == 'plan':
        task.mkdir()
        return plan(task,manifest)
    with ExitStack() as stack:
        for path in (task/'batch.lock', ROOT/'local-runs/tbcmp15/batch.lock'):
            if path.parent == task or path.exists():
                lock = stack.enter_context(path.open('a' if path.parent==task else 'r'))
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if read(task/'plan.json') != manifest:
            raise ValueError('Registered passage schedule changed')
        if args.action == 'seal':
            return seal_all(task,manifest)
        slots = manifest['slots']
        progress = task/'progress.jsonl'
        done = lines(progress) if progress.exists() else []
        for i,row in enumerate(done):
            slot = active(task,slots[i])
            if (row['identity'] != slot['identity'] or row['session'] != slot['session']
                    or row['state'] not in ('AUDITED','REVIEWED_SKIP')):
                raise ValueError('Passage records differ from the scheduled prefix')
        remaining = slots[len(done):]
        if not remaining:
            return
        if args.action in ('retry','review-skip'):
            return review(task,active(task,remaining[0]),args)
        if args.limit < 1:
            parser.error('--limit must be positive')
        stopping = False

        def stop(signum,frame):
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGINT,stop)
        signal.signal(signal.SIGTERM,stop)
        for slot in remaining[:args.limit]:
            if stopping:
                break
            execute(task,active(task,slot))


if __name__ == '__main__':
    main()
