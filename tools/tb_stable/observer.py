"""Ordered teardown of the R92 observer in a task-owned runner."""
import gc
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch
import weakref


STAGES = ('stopping','executor_closed','node_destroyed','context_shutdown',
          'context_destroyed','references_released')
LOG = 'observer-close.jsonl'


class Lifetime:
    """Own the same Humble single-threaded executor across all spin_once calls.

    Do not register the default executor's late shutdown callback. It would
    keep its current callback iterator alive until after node destruction.
    """
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor

        self.executor = SingleThreadedExecutor()
        self.scope = patch.object(rclpy,'get_global_executor',lambda:self.executor)
        self.scope.start()

    def mark(self, stage):
        sample = dict(stage=stage,monotonic_ns=time.monotonic_ns(),pid=os.getpid(),
                      session=int(os.environ['NET01_SESSION_ID']),case=str(self.directory),
                      tids=sorted(int(t) for t in os.listdir('/proc/self/task')))
        with (self.directory/LOG).open('x' if stage=='stopping' else 'a') as log:
            print(json.dumps(sample),file=log)

    def close(self, node):
        import rclpy

        self.scope.stop()
        del self.scope
        self.directory = node.directory
        self.mark('stopping')
        context = node.context
        self.refs = dict(node=weakref.ref(node),context=weakref.ref(context),
                         executor=weakref.ref(self.executor))
        node.executor = None
        if not self.executor.shutdown(timeout_sec=0):
            raise RuntimeError('Observer still executing a callback')
        if node.comparison_measurement:
            # The already-saved TakeTrace retains the node. Its executor hook
            # closes over the previous bound method and all observed readers.
            self.refs['trace'] = weakref.ref(node._comparison_take_trace)
            del self.executor._take_subscription
            del node._comparison_take_trace
        del self.executor
        self.mark('executor_closed')
        node.destroy_node()
        self.mark('node_destroyed')
        rclpy.shutdown()
        self.mark('context_shutdown')
        context.destroy()
        self.mark('context_destroyed')
        # NetworkObserver.__init__ also publishes itself to run_network_case.
        sys.modules[type(node).__module__].observer = None

    def finish(self):
        gc.collect()
        retained = [name for name,ref in self.refs.items() if ref() is not None]
        if retained:
            raise RuntimeError(f'Observer references retained after shutdown: {retained}')
        self.mark('references_released')


def overlay(task, runner):
    text = runner.read_text()
    start = '    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)\n'
    end = '        observer.destroy_node()\n        rclpy.shutdown()\n'
    if runner != task/'t98-runner.py' or text.count(start)!=1 or text.count(end)!=1:
        raise ValueError('Unknown observer setup or shutdown')
    text = text.replace(start,start+'''    from tools.tb_stable.observer import Lifetime
    lifetime = Lifetime()
''').replace(end,'''        lifetime.close(observer)
        del observer
        lifetime.finish()
''')
    runner.chmod(0o644)
    runner.write_text(text)
    runner.chmod(0o444)


def verify(case):
    case = Path(case)
    stages = [json.loads(line) for line in (case/LOG).read_text().splitlines()]
    ready = json.loads((case.parent/'ready'/f'{case.name}.json').read_bytes())
    owner = json.loads(case.with_name(case.name+'.owned-runner.json').read_bytes())
    display = json.loads(case.with_name(case.name+'.display.json').read_bytes())
    pid,session = owner['pid'],ready['network']['session_id']
    times = [display['runner_ns'],*(r['monotonic_ns'] for r in stages),display['cleanup_ns']]
    if (tuple(r['stage'] for r in stages)!=STAGES or display['runner_exit']!=0
            or display['runner_pid']!=pid or owner['case']!='/mnt/'+ready['case_relative_phase']
            or any(a>=b for a,b in zip(times,times[1:]))
            or any((r['case'],r['session'],r['pid'])!=(owner['case'],session,pid)
                   or pid not in r['tids'] for r in stages)):
        raise ValueError('Mismatched runner or incomplete observer shutdown')
    return stages
