"""EXP-08 fixed pilots. Only 'run' releases a scheduled physical attempt."""
from pathlib import Path
import shutil
import sys
from unittest.mock import patch

from tools.tb_passage import batch as base
from tools.tb_passage.batch import ROOT, read, run
from tools.exp08.fixed_orders import FIXTURES, build, schedule


CODE = Path(__file__).resolve().parent
ENTRY = run.relative(CODE/'fixed_hq.py')
ENTRIES = dict(NR=base.ENTRIES['NR'], C1=ENTRY, C2=ENTRY)
SESSION_BASE = 2026130100
TASK_NAME = 'tb8fix18'
prepare_passage = base.prepare


def plan(task, manifest):
    (task/'inputs').mkdir()
    (task/'observe').mkdir()
    run.save(task/'plan.json',manifest)
    for slot in manifest['slots']:
        scene, arm = slot['scenario'],slot['variant']
        run.save(task/'inputs'/f'{scene}-{arm}.json',build(scene,arm))


def prepare(task, slot):
    """Add the EXP-08 entry, archive all its sources in the existing sealed order."""
    name = slot['identity']
    paths = [CODE/f'{p}.py' for p in ('fixed','fixed_orders','fixed_hq','fixed_audit','execution')]
    paths += [CODE.parent/p for p in ('exp03/recovery_bootstrap.py','exp03/recovery_fault_bootstrap.py',
                                      'exp02/s07_delay_analysis.py','exp03/cbs.py','exp03/planning.py',
                                      'exp03/resource_leasing.py','exp03/intersection_workorder.py',
                                      'exp03/resource_bootstrap.py','exp03/prepare.py')]
    paths += [ROOT/'local-runs/e02cal/run-20261210-140904/summary.json']
    bindings = run.file_bindings(paths)
    save = run.save

    def seal(path,value):
        if path == task/'prepared'/f'{name}.json':
            ready = value['ready']
            coord = ready['coordination_variant']
            coord['hq_bootstrap'] = ENTRIES[slot['variant']]
            coord['source_sha256'].update(bindings)
            ready['exp02']['source_bindings'].update(bindings)
            ready['exp08_fixed'] = dict(stage='EXP-08', slot=slot,
                eligibility='Verified physical handoffs, sealed auxiliary legs counted separately')
            ready['purpose'] = ready['formal_checkpoint']['scope'] = (
                f"EXP-08 Waffle ROS-A0 fixed pilot {slot['scenario']} {slot['variant']}")
            ready['evaluation'].update(entry='tools/exp08/fixed_audit.py',
                primary='physical passage, ownership, intervention and clearance')
            for source in paths:
                dest = task/f'{name}-src'/source.relative_to(ROOT)
                dest.parent.mkdir(parents=True,exist_ok=True)
                shutil.copy2(source,dest)
        save(path,value)

    with patch.object(run,'save',seal), patch.multiple(base,FIXTURES=FIXTURES,build=build):
        prepare_passage(task,slot)


def execute(task,slot):
    """Never repeat a consumed case or run past a failed review gate."""
    for earlier in read(task/'plan.json')['slots'][:slot['index']-1]:
        actual = base.active(task,earlier)
        if not read(task/'audit'/(actual['identity']+'.json'))['gate_pass']:
            raise RuntimeError('Previous pilot requires review')
    name = slot['identity']
    sealed = read(task/'prepared'/f'{name}.json')
    if (sealed['ready']['exp08_fixed']['slot'] != slot
            or sealed['slot']['session_id'] != slot['session']):
        raise ValueError('Unexpected EXP-08 fixed identity')
    if not base.states(task,name):
        base.invoke([sys.executable,'-B','tools/exp02/run.py','--task',task.name,'run',name],
                    task/f'{name}.run.log')
    if base.states(task,name)[-1]['state'] != 'QUALIFIED_WINDOW':
        raise RuntimeError(f'{name}: original closure unavailable, retained for review')
    audit = task/'audit'/f'{name}.json'
    if not audit.exists():
        base.invoke([sys.executable,'-B','-m','tools.exp08.fixed_audit',run.relative(task/name)],
                    task/f'{name}.audit.log')
    data = read(audit)
    if any(data[k] != v for k,v in slot.items()):
        raise ValueError(f'{name}: inconsistent post-exit identity')
    fields = ('full_window','success_count','goal_count','completion_s','overlap_s','positive_contact',
              'ros_qualified','native_qualified','lease_verified','passage_complete',
              'clearance_count','clearance_successes','gate_pass','gate_failures')
    base.record(task,slot,'AUDITED' if data['gate_pass'] else 'REVIEW_REQUIRED',
                audit=run.relative(audit),**{k:data[k] for k in fields})
    if not data['gate_pass']:
        raise RuntimeError(f"{name} stopped for review: {data['gate_failures']}")


def main():
    if 'review-skip' in sys.argv:
        raise ValueError('The EXP-08 fixed gate does not support bypassing a pilot')
    if '--task' not in sys.argv:
        sys.argv[1:1] = ['--task',TASK_NAME]
    if '--session-base' not in sys.argv:
        sys.argv[1:1] = ['--session-base',str(SESSION_BASE)]
    with patch.multiple(base,schedule=schedule,plan=plan,prepare=prepare,execute=execute):
        return base.main()


if __name__ == '__main__':
    main()
