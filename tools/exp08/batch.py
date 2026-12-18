"""EXP-08 serial exploration. Only run may launch Gazebo; no automatic retry."""
import argparse
from contextlib import ExitStack
import fcntl
import json
from pathlib import Path
import re
import signal
from unittest.mock import patch

from tools.tb_compare import batch as base
from tools.tb_compare.batch import REPO, read, run
from tools.tb_t98 import batch as t98
from tools.tb_t98.batch import sources as t98_sources
from .plan import condition, DEFAULTS, check_manifest, manifest, metadata, selected_entries


CODE = Path(__file__).resolve().parent
RUNS = REPO/'local-runs'
DECISION = REPO/'results/exploration-exp08/s02-scope.json'
S02 = {'n1b','n1a','n1n'}
DISPATCH = ('hq','explore_launch','explore_config','geometry','solver','coordinator','execution','relay')
SUPPORT = ('planning', 'cbs', 'resource_leasing', 'exploration_shadow', 'exploration_coordinator',
           'exploration_relay', 'exploration_fence', 'exploration_segments', 'exploration_certificate',
           'exploration_children','analyze','follow_path_dispatch','resource_bootstrap',
           'rooms_hq','rooms_config','recovery_bootstrap','recovery_fault_bootstrap')


def shared_sources():
    return [CODE/(name+'.py') for name in ('plan','batch','audit','passage_audit',
           'fixed','fixed_orders','fixed_audit','fixed_review',*DISPATCH)] + [
        CODE.parent/'exp03'/(name+'.py') for name in SUPPORT] + [
        CODE.parent/'tb_passage/audit.py', CODE.parent/'exp02/s07_delay_analysis.py',
        CODE.parent/'exp02/region_goal_bootstrap.py',
        REPO/'net01/navigation_stage/continuous_slam_launch.py', DECISION,
        *(RUNS/'tb8fix18'/path for path in ('plan.json','progress.jsonl','fixed-reviews.jsonl'))]


def sources(config):
    return t98_sources(config) + shared_sources()


def task_path(name):
    if not re.fullmatch('tb8[a-z0-9-]{1,9}', name):
        raise ValueError('Use a new short identifier beginning with tb8')
    return RUNS/name


def progress(task):
    return base.lines(task/'progress.jsonl') if (task/'progress.jsonl').exists() else []


def fixed_gate():
    """Preserve the three failed S02 outcomes, waive only the named prerequisite."""
    from . import fixed, fixed_audit, fixed_review

    task = RUNS/fixed.TASK_NAME
    plan = read(task/'plan.json')
    if plan != fixed.schedule(task,fixed.SESSION_BASE):
        raise ValueError('Unexpected EXP-08 fixed pilot schedule')
    decision = read(DECISION)
    waived = decision['waived_research_prerequisites']
    reviews = {item['slot']:item for item in base.lines(fixed_review.REVIEW)}
    if (decision['id']!='exp08-tb8fix18-s02-prerequisite-20261218' or decision['task']!=task.name
            or run.relative(fixed_review.REVIEW)!=decision['reviews'] or set(waived)!=S02
            or set(reviews)!=S02):
        raise ValueError('No matching fixed S02 decision and diagnostic evidence')
    blocked = []
    for scheduled,entry in zip(plan['slots'],progress(task),strict=True):
        slot = fixed.base.active(task,scheduled)
        name = slot['identity']
        path = task/'audit'/f'{name}.json'
        audit = read(path)
        proof = read(task/'post-exit'/name/'proof.json')
        admitted = read(task/'prepared'/f'{name}.json')['slot']
        run.run_batch.verify_post_exit(proof,admitted)
        errors = fixed_audit.failures(audit)
        if (entry['identity']!=name or entry['session']!=slot['session'] or entry['audit']!=run.relative(path)
                or admitted['id']!=name or admitted['session_id']!=slot['session']
                or any(audit[k]!=v for k,v in slot.items())
                or proof['original_run_stop_network_qualification'] is not True
                or not all(proof['engineering_checks'][k] is True for k in run.run_batch.ENGINEERING_GATES)
                or audit['positive_contact'] or audit['unauthorized_occupancy']
                or entry['gate_failures']!=errors or audit['gate_failures']!=errors):
            blocked.append(name)
            continue
        if slot['scenario']=='S02' and name in waived:
            # Recheck the original terminal, missing interval and same-UUID release failure.
            facts = fixed_review.budget_review(slot)
            record, scope = reviews[name], waived[name]
            if (record['state']!='DIAGNOSTIC_REVIEW' or not facts.items() <= record.items()
                    or entry['state']!='REVIEW_REQUIRED' or entry['gate_pass'] or audit['gate_pass']
                    or scope['session']!=slot['session'] or scope['uuid']!=facts['uuid']
                    or errors!=scope['gate_failures'] or (name=='n1a' and
                    audit['native_witness']['last_sim_ns']!=scope['native_last_sim_ns'])):
                blocked.append(name)
        elif (entry['state']!='AUDITED' or not entry['gate_pass'] or not audit['gate_pass'] or errors):
            blocked.append(name)
    if blocked:
        raise RuntimeError('Fixed pilot gate failed. Exploration blocked by '+', '.join(blocked))


def pilot_gate(witnesses):
    """Require full registered d/r pilot and live C1/C2 handoffs before sealing formal."""
    signatures = run.file_bindings(shared_sources())
    evidence = []
    handoffs = set()
    clear = False
    for i,name in enumerate(witnesses):
        task = task_path(name)
        plan = check_manifest(task, read(task/'plan.json'))
        if plan['stage'] != ('pressure' if i else 'pilot'):
            raise ValueError('First cite the full exploration pilot, then optional pressure pilots')
        for scheduled, row in zip(plan['slots'],progress(task),strict=True):
            slot = base.active_slot(task,scheduled)
            case = slot['identity']
            ready = read(task/'ready'/f'{case}.json')
            audit = read(task/'audit'/f'{case}.json')
            cfg = slot['coordination_variant']
            if (row['identity'] != case or row['session'] != slot['session']
                    or row['state'] != 'AUDITED' or audit['session'] != row['session']
                    or not audit['observed_window_qualified'] or audit['coordination_variant'] != cfg
                    or audit['positive_contact'] or audit['exp08'] != metadata(plan,slot)
                    or not signatures.items() <= ready['exp02']['source_bindings'].items()):
                raise ValueError(f'Incomplete, altered or unqualified pilot {task.name}/{case}')
            passage = audit['passage']
            dual = audit['contact']['ros_qualified'] and audit['contact']['native_qualified']
            if not dual or cfg=='C0':
                continue
            if passage['strict_handoffs']:
                handoffs.add(cfg)
            if passage['clear_dispatches']:
                clear = True
            evidence.append(dict(task=name, identity=case, coordination=cfg,
                                 handoffs=passage['strict_handoffs'], clear=passage['clear_dispatches']))
    if handoffs != {'C1','C2'} or not clear:
        raise ValueError('Pilot needs both C1 and C2 actual handoffs and an unobstructed dispatch')
    return evidence


def prepare_task(task, plan, *, successor=None):
    """Retain the original T98 runner, work order validation and host bindings."""
    save = run.save
    slots = plan['slots'] if successor is None else [successor]
    lookup = {s['identity']:s for s in slots}
    gate = task/'pilot-gate.json'
    if plan['stage']=='formal' and not successor:
        verified = pilot_gate(plan['witnesses'])

    def seal(path, value):
        if path == task/'plan.json':
            save(path,value)
            path.chmod(0o444)
            if plan['stage']=='formal':
                save(gate, verified)
            return
        if path.parent in (task/'workorders',task/'prepared'):
            slot = lookup[path.stem]
            arm = metadata(plan,slot)
            scope = f"EXP-08 {plan['stage']} F1 {slot['assignment_variant']} {slot['coordination_variant']}"
            if path.parent == task/'workorders':
                value.update(scope=scope,exp08=arm,exp08_scope_decision=run.relative(DECISION))
            else:
                ready = value['ready']
                ready['exp08'] = arm
                ready['exp08_scope_decision'] = run.relative(DECISION)
                ready['evaluation']['entry'] = 'tools/exp08/audit.py'
                ready['purpose'] = ready['formal_checkpoint']['scope'] = scope
                hq, launcher = selected_entries(slot)
                ready['coordination_variant'].update(hq_bootstrap=hq,localization_launcher=launcher)
                if plan['stage']=='formal':
                    binding = run.file_bindings([gate])
                    ready['exp02']['source_bindings'].update(binding)
                    ready['coordination_variant']['source_sha256'].update(binding)
        save(path,value)

    with ExitStack() as stack:
        stack.enter_context(patch.multiple(t98,condition=condition,sources=sources))
        stack.enter_context(patch.object(run,'save',seal))
        order = plan
        if successor:
            # The same scene, compiled observer and immutable task shim are reused.
            primary = read(task/'prepared'/(successor['identity'][:-1]+'.json'))['ready']
            for name,digest in primary['exp02']['source_bindings'].items():
                if run.digest(REPO/name) != digest:
                    raise ValueError(f'Sealed source changed for startup successor: {name}')
            old = task/'t98-runner.py', [task/'shim'/n for n in ('bwrap','python3','ros2')]
            stack.enter_context(patch.object(t98.layouts,'plan',return_value=None))
            stack.enter_context(patch.object(t98,'runner_overlay',return_value=old))
            order = dict(plan,slots=slots)
        t98.plan(task,order)


def new_plan(task,args):
    stage, first = DEFAULTS.get(task.name,(None,None))
    stage = args.stage or stage
    first = args.first_session if args.first_session is not None else first
    if first is None or not stage:
        raise ValueError('Custom batches need --stage and --first-session')
    witnesses = [args.pilot, *args.supplement] if args.pilot else []
    if args.supplement and not args.pilot:
        raise ValueError('Pressure observations do not replace the main pilot')
    return manifest(task.name,stage,first,pressure=args.block,witnesses=witnesses)


def execute(task,plan,slot):
    """Use the base T98 closure protocol. Preserve incomplete attempts for review."""
    name = slot['identity']
    if not base.states(task,name):
        fixed_gate()
    expected = metadata(plan,slot)
    ready = read(task/'prepared'/f'{name}.json')['ready']
    if (ready['exp08'] != expected or ready['exp05_maps']['coordination_variant'] != slot['coordination_variant']
            or ready['fixed_seeds']['physics_seed'] != slot['physics_seed']):
        raise ValueError(f'{name}: condition differs from sealed pilot or formal task')
    invoke, record = base.invoke, base.record

    def invoke_exp08(cmd,log):
        if cmd[2:4] == ['-m','tools.tb_t98.audit']:
            cmd = [*cmd[:3],'tools.exp08.audit',*cmd[4:]]
        invoke(cmd,log)

    def record_exp08(task,slot,state,**fields):
        row = read(REPO/fields['audit'])
        if row['exp08'] != expected or row['coordination_variant'] != slot['coordination_variant']:
            raise ValueError(f'{name}: EXP-08 audit mismatch')
        review = (not fields['ros_qualified'] or not fields['native_qualified']
                  or fields['observer_returncode'] != 0 or fields['native_observer_returncode'] != 0)
        record(task,slot,state,**fields,coordination=slot['coordination_variant'],arm=slot['arm'],
               block=slot['block'],stage=plan['stage'],handoffs=row['passage']['strict_handoffs'],
               review_gap=review)
        if review:
            raise RuntimeError(f'{name}: monitoring gap. Review before further dispatch')
    with patch.multiple(base,invoke=invoke_exp08,record=record_exp08):
        t98.execute(task,slot)


def review_required(task,done):
    reviews = task/'monitor-reviews.jsonl'
    accepted = {r['slot'] for r in base.lines(reviews)} if reviews.exists() else set()
    return [r['identity'] for r in done if r.get('review_gap') and r['identity'] not in accepted]


def dispatch(task,plan,args):
    done = progress(task)
    for i,entry in enumerate(done):
        slot = base.active_slot(task,plan['slots'][i])
        if (entry['state'] not in ('AUDITED','REVIEWED_SKIP') or entry['identity'] != slot['identity']
                or entry['session'] != slot['session']):
            raise ValueError('Earlier output is unsafe or differs from scheduled prefix')
    gaps = review_required(task,done)
    if args.action=='review-gap':
        if gaps != [args.identity] or not args.reason.strip():
            raise ValueError('Specify the paused monitor gap and reason')
        run.run_batch.append(task/'monitor-reviews.jsonl',args.identity,'ACKNOWLEDGED_GAP',reason=args.reason)
        return
    if gaps:
        raise ValueError(f'Unreviewed monitoring gap: {gaps}')
    pending = plan['slots'][len(done):]
    if not pending:
        print('Schedule finished',flush=True)
        return
    if args.action in ('retry','review-skip'):
        slot = base.active_slot(task,pending[0])
        if args.action=='retry':
            result = read(task/slot['identity']/'result.json')
            if result.get('smoke_started') is not False or result.get('autonomy_start_sim') is not None:
                raise ValueError('Only a verified startup failure can receive a successor')
        elif plan['stage']!='formal':
            raise ValueError('Skipped pilots cannot satisfy the admission gate')
        with patch.object(base,'prepare',lambda task,s: prepare_task(task,plan,successor=s)):
            return base.review(task,slot,args)
    if args.limit < 1:
        raise ValueError('Use a positive run limit')
    stopping = False

    def stop(signum,frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    # First run is always reviewed separately, even when given a larger limit.
    for slot in pending[:args.limit if done else 1]:
        if stopping:
            break
        execute(task,plan,base.active_slot(task,slot))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',required=True)
    commands = parser.add_subparsers(dest='action',required=True)
    for action in ('plan','preview'):
        cmd = commands.add_parser(action)
        cmd.add_argument('--stage',choices=('pilot','pressure','formal'))
        cmd.add_argument('--first-session',type=int)
        cmd.add_argument('--block',action='append',nargs=3,default=[],metavar=('BLOCK','ARMS','SEED'))
        cmd.add_argument('--pilot')
        cmd.add_argument('--supplement',action='append',default=[])
    commands.add_parser('run').add_argument('--limit',type=int,default=1)
    for action in ('retry','review-skip','review-gap'):
        cmd = commands.add_parser(action)
        cmd.add_argument('identity')
        cmd.add_argument('--reason',required=True)
    args = parser.parse_args()
    task = task_path(args.task)
    if args.action in ('plan','preview'):
        plan = new_plan(task,args)
        if args.action=='preview':
            return print(json.dumps(plan,indent=2))
        return prepare_task(task,plan)
    with (task/'batch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        dispatch(task,check_manifest(task,read(task/'plan.json')),args)


if __name__ == '__main__':
    main()
