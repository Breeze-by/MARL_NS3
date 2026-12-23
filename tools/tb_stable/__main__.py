"""Plan, run or archive one isolated Waffle communication order with native fixes."""
from pathlib import Path
from unittest.mock import patch

from tools.tb_comm import __main__ as study
from tools.tb_t98.baseline import REPO, base, read, run
from . import native, observer


HERE = Path(__file__).resolve().parent
SOURCES = [HERE/name for name in ('__main__.py','native.py','observer.py','dds_build.sh',
                                  'dds_reader.patch','gazebo_build.sh','gazebo_transport.patch')]
SOURCES.extend(REPO/source for source in native.MOUNTS)


def contract():
    return dict(revision='waffle-process-close-v1',libraries=native.MOUNTS,
                sources=run.file_bindings(SOURCES))


def witness(case, seed):
    ready = read(case.parent/'ready'/f'{case.name}.json')
    if ready['fixed_seeds']['physics_seed']!=seed:
        raise ValueError('Wrong stability witness order')
    return dict(observer=observer.verify(case),
                libraries=native.verify(case,ready['network']['session_id']))


def main():
    # Reuse the single-order communication CLI and its original acceptance
    # and archive sequence. Limit all adaptations to this invocation.
    schedule,seal = study.managed.schedule,study.baseline.seal_gateway
    mount,check = study.limits.overlay,study.check
    verify,verify_wire,invoke = study.verify,study.wire.verify,base.invoke

    def scheduled(name,cases,period):
        return dict(schedule(name,cases,period),tb_stable=contract())

    def sealed(task,order,save,period):
        seal(task,order,save,period)
        ready = order['ready']
        ready['tb_stable'] = read(task/'plan.json')['tb_stable']
        ready['purpose'] = ready['formal_checkpoint']['scope'] = (
            ready['purpose']+', task-local Fast DDS, Gazebo transport and ordered observer shutdown')

    def mounted(task,runner,arm,seed):
        mount(task,runner,arm,seed)
        observer.overlay(task,runner)
        native.overlay(task,runner)

    def checked(task,slot,ready,arm):
        config = check(task,slot,ready,arm)
        planned = read(task/'plan.json').get('tb_stable')
        if planned!=contract() or ready.get('tb_stable')!=planned:
            raise ValueError('Stability contract differs from the plan or installed inputs')
        return config

    def invoke_audit(cmd,log):
        if cmd[:5]==['bash','net01/ros-python.sh','-m','tools.tb_comm','--evaluate']:
            cmd[3] = 'tools.tb_stable'
        return invoke(cmd,log)

    def evidence(case,arm,seed):
        return dict(verify_wire(case,arm,seed),stability=witness(case,seed))

    def verified(task,slot,arm,retry):
        verify(task,slot,arm,retry)
        if retry:
            name = slot['identity']
            saved = read(task/'comm-audit'/f'{name}.json')
            if saved['evidence']['stability']!=witness(task/name,slot['physics_seed']):
                raise ValueError('Archived stability evidence differs from the observed processes')

    with (patch.multiple(study,SOURCES=[*study.SOURCES,*SOURCES],check=checked,verify=verified),
          patch.object(study.managed,'schedule',scheduled),
          patch.object(study.baseline,'seal_gateway',sealed),
          patch.object(study.limits,'overlay',mounted),
          patch.object(study.wire,'verify',evidence),
          patch.object(base,'invoke',invoke_audit)):
        study.main()


if __name__=='__main__':
    main()
