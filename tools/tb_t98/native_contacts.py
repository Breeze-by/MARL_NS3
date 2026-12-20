"""Mount this order's native contact recorder into the derived Gazebo world."""
import json
from pathlib import Path
from xml.etree import ElementTree as ET


CALIBRATION = Path(__file__).resolve().parents[2]/'inputs/navigation-stage-v3/contact-manager'
BACKEND = 'gazebo-contact-manager-v1'
LIBRARY = 'libtb_native_contacts.so'
STOP_LIBRARY = 'libtb_server_stop.so'


def install(case, config):
    world_path = case/'effective_world.sdf'
    metadata = world_path.with_suffix('.adaptation.json')
    world_text = world_path.read_text()
    world = ET.fromstring(world_text).find('world')
    directory = case.parent/'observe'
    plugin = directory/LIBRARY
    output = directory/f'{case.name}.native.jsonl'
    session = config['network']['session_id']
    if (not plugin.is_file() or world_text.count('</world>') != 1
            or world.find("plugin[@name='tb_native_contacts']") is not None):
        raise RuntimeError('Expected a fresh derived world and a built native contact plugin')
    element = ET.Element('plugin', name='tb_native_contacts', filename=str(plugin))
    ET.SubElement(element, 'output').text = str(output)
    ET.SubElement(element, 'session_id').text = str(session)
    plugins = ET.tostring(element, encoding='unicode')
    # The calibration fixture has no launch supervisor and uses only the recorder.
    if 'tb_t98' in config:
        stop_library = directory/STOP_LIBRARY
        if not stop_library.is_file() or world.find("plugin[@name='tb_server_stop']") is not None:
            raise RuntimeError('Expected exactly one task-owned server stop plugin')
        stop = ET.Element('plugin', name='tb_server_stop', filename=str(stop_library))
        ET.SubElement(stop, 'session_id').text = str(session)
        plugins += ET.tostring(stop, encoding='unicode')
    world_path.write_text(world_text.replace('</world>', plugins + '</world>'))
    adaptation = json.loads(metadata.read_text())
    adaptation['native_contacts'] = dict(backend=BACKEND, plugin=str(plugin), output=str(output),
                                         session_id=session, world=world.attrib['name'])
    metadata.write_text(json.dumps(adaptation, indent=2) + '\n')


def require_ready(path, world, session, pid=None):
    """Read only the two startup records. The first one alone cannot admit a run."""
    path = Path(path)
    with path.open('rb') as stream:
        waiting, ready = (json.loads(stream.readline()) for _ in range(2))
    if (waiting['kind'] != 'native_waiting' or waiting['backend'] != BACKEND
            or waiting['world'] != world or waiting['session_id'] != session
            or (pid is not None and waiting['pid'] != pid)
            or waiting['stamp_trace_format'] != 'sim_ns_lines_v1'
            or waiting['stamp_trace_file'] != path.name + '.stamps'
            or ready['kind'] != 'native_ready' or ready['packets'] != 1
            or not 0 < ready['first_sim_ns'] == ready['last_sim_ns']
            or ready['arrival_monotonic_ns'] < waiting['arrival_monotonic_ns']
            or ready['serialization_errors'] != 0):
        raise ValueError('Missing or inconsistent first native contact sample')
    return waiting


def calibrate(case):
    """Exercise the real plugin in the isolated EXP-02 wall and wheel fixture."""
    import os
    import signal
    import subprocess
    from tools.exp02 import calibrate as fixture
    from tools.exp02.native_contacts import build

    directory = case.parent/'observe'
    directory.mkdir(exist_ok=True)
    build(directory, world_plugin=True)
    fixture.make_world(case)
    (case/'calibration.world').rename(case/'effective_world.sdf')
    fixture.save(case/'effective_world.adaptation.json', {})
    install(case, dict(network=dict(session_id=1)))
    contract = json.loads((case/'contract.json').read_text())
    contract.update(native_backend=BACKEND, native_plugin=LIBRARY)
    fixture.save(case/'contract.json', contract)
    env = dict(os.environ, GAZEBO_PLUGIN_PATH='/opt/ros/humble/lib:' + os.environ.get('GAZEBO_PLUGIN_PATH', ''))
    native = directory/f'{case.name}.native.jsonl'
    with (case/'gzserver.log').open('x') as log:
        server = subprocess.Popen(['gzserver', '--verbose', '--seed', '620296',
                                   '-s', 'libgazebo_ros_init.so', str(case/'effective_world.sdf')],
                                  env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            fixture.exercise(case, server, native)
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
            status = server.wait(timeout=10)
    if status:
        raise RuntimeError(f'Gazebo contact calibration exited {status}')
    require_ready(native, 'exp02cal', 1, server.pid)
    final = list(fixture.records(native))[-1]
    stamps = [int(t) for t in Path(str(native) + '.stamps').read_text().splitlines()]
    if (final['kind'] != 'native_end' or final['reason'] != 'world_plugin_closed'
            or not final['stamp_trace_complete'] or final['serialization_errors']
            or len(stamps) != final['packets'] or len(stamps) != final['stamp_trace_lines']
            or not final['floor_pairs'] or any(b-a != 1_000_000 for a,b in zip(stamps, stamps[1:]))):
        raise ValueError('Incomplete physics contact calibration')
    return fixture.summarize(case, native)
