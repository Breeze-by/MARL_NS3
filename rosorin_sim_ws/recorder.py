"""Build the independent R92 recorder overlay for ROSOrin orders only."""
from pathlib import Path

from tools.tb_stable import native
from tools.tb_comm.limits import replace_once

ENTRY = '/mnt/tools/exp02/observe.py'


def derive(destination):
    source = (native.ROOT/'tools/exp02/observe.py').read_text()
    start = '        executor.add_node(node)'
    source = replace_once(source, start, start + '''
        import gc
        import sys
        import weakref
        sys.path.insert(0, '/mnt')
        from tools.tb_stable import native
        library = native.mapping(Path('/proc/self/maps').read_text().splitlines(), native.DDS)
        def stage(name, **data):
            print(json.dumps(dict(role='independent_observer', pid=os.getpid(),
                                  stage=name, monotonic_ns=time.monotonic_ns(), **data)), flush=True)
        stage('library_verified', mapping=library)
''')
    source = replace_once(source, '''                executor.shutdown()
                node.destroy_node()
                rclpy.try_shutdown()''', '''                stage('stopping')
                context = node.context
                refs = dict(executor=weakref.ref(executor), node=weakref.ref(node),
                            recorder=weakref.ref(recorder), context=weakref.ref(context))
                # No outstanding spin or wait-set may own a reader at teardown.
                executor.remove_node(node)
                if not executor.shutdown(timeout_sec=0):
                    raise RuntimeError('Independent observer callback still active')
                del executor
                stage('executor_closed')
                # Recorder owns partial callbacks pointing back to itself.
                recorder.subscriptions.clear()
                node.destroy_node()
                del recorder, node
                stage('node_destroyed')
                rclpy.shutdown()
                context.destroy()
                del context
                gc.collect()
                retained = [key for key, ref in refs.items() if ref() is not None]
                if retained:
                    raise RuntimeError(f'Independent observer retained {retained}')
                stage('references_released')''')
    compile(source, ENTRY, 'exec')
    destination.write_text(source)
    destination.chmod(0o444)


def overlay(task):
    derive(task/'rosorin/observe.py')
    shim = task/'shim/bwrap'
    site = "        sidecar = '/mnt/net01/time_controller.py'"
    insert = f"""        if {ENTRY!r} in argv:
            script = Path(__file__).resolve().parents[1]/'rosorin/observe.py'
            argv[pos:pos] = ['--ro-bind', str(script), {ENTRY!r},
                             '--ro-bind', str(repo/{native.DDS!r}), {native.MOUNTS[native.DDS]!r}]
"""
    shim.write_text(replace_once(shim.read_text(), site, insert+site))


def verify(task, case):
    """The end of the data stream alone is not a successful process exit."""
    import json
    events = [json.loads(line) for line in (task/'execution.jsonl').read_text().splitlines()]
    exit_row, = (e for e in events if e['slot']==case and e['state']=='HOST_EXITED')
    if exit_row['observer_returncode'] != 0:
        raise RuntimeError(f"Independent observer exit {exit_row['observer_returncode']}")
    with (task/'observe'/f'{case}.jsonl').open() as stream:
        pid = json.loads(next(stream))['pid']
    log = task/'driver-logs'/f'{case}.observe.log'
    stages = [json.loads(line) for line in log.read_text().splitlines()
              if line.startswith('{"role": "independent_observer",')]
    if ([s['stage'] for s in stages] != ['library_verified','stopping','executor_closed',
                                        'node_destroyed','references_released']
            or any(s['pid'] != pid for s in stages)):
        raise RuntimeError('Incomplete independent observer shutdown')
    native.mapping([stages[0]['mapping']],native.DDS)
