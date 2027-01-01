import json, os, time, sys
from pathlib import Path
from xml.etree import ElementTree as ET
from drive.model import model
from tools.tb_t98 import secure_dds
source = Path('/mnt/local-runs/tbdplx03')
world = ET.parse(source/'x1f1a2/effective_world.sdf')
w = world.find('world')
w.remove(w.find('plugin[@name="net01_time_control"]'))
w.find('plugin[@name="tb_native_contacts"]/output').text='/tmp/contacts.jsonl'
for i in range(1,4):
    w.append(ET.fromstring(model(name=f'tb{i}', pose=f'{i-4} -1.9 0 0 0 0', use_ekf=True)))
world.write('/tmp/probe.world')
secure_dds.create(secure_dds.ROOT)
os.environ.update(secure_dds.security_env(secure_dds.ROOT,92))
from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from nav.fusion import localization
import derived as launch

root = Path('/tmp')
session = 2026399003
(root/'network-gateway-production-exit.json').write_text(
    json.dumps(dict(case=str(root), session_id=session, actual_main_return_code=0)))
worker = root/'worker.py'
worker.write_text("""import signal,sys,time
def finish(*args):
    time.sleep(.09)
    sys.exit(0)
signal.signal(signal.SIGINT,finish)
signal.pause()
""")
launch.ENDPOINT = str(worker)
def idle(role, name):
    return ExecuteProcess(cmd=[sys.executable,'-B',str(worker),role,name])

ports = idle('sim','ports')
order = launch.RELAY_EXIT_ORDER
names = {idle(r,n):(r,n) for r in launch.ROBOT_DOMAINS for n in order}
filters = {}
for robot in launch.ROBOT_DOMAINS:
    nodes = localization('/'+robot,[('/tf','tf'),('/tf_static','tf_static')])
    for action,name in zip(nodes,('raw_imu','imu_filter','ekf'),strict=True):
        filters[action]=(robot,name)
names.update(filters)
# Real central graph processes are not started. Only test their shutdown queue.
central = ['bound_peer.py','shared_navigation_map.py']
for name in central:
    names[ExecuteProcess(cmd=[sys.executable,str(worker),'/mnt/net01/'+name])] = ('central',name)
server = ExecuteProcess(cmd=['gzserver','--verbose','/tmp/probe.world','-slibgazebo_ros_init.so',
    '-slibgazebo_ros_factory.so','-slibgazebo_ros_force_system.so','--ros-args','--params-file',
    '/media/nav/clock.yaml','--'], output='screen')
names[ports] = ('sim','ports')
names[server] = ('sim','gzserver')
ready, exits, codes = set(), [], {}
def on_output(event):
    if event.action in filters and b'Gravity established' in event.text:
        ready.add(event.action)
        if len(ready)==3:
            global start
            start=time.monotonic()
            return [EmitEvent(event=Shutdown(reason='shutdown probe',due_to_sigint=True))]
def on_exit(event,context):
    exits.append(names[event.action])
    codes[names[event.action]] = event.returncode
service = LaunchService(noninteractive=True)
service.include_launch_description(LaunchDescription([
    *launch.orderly_shutdown(root,session,ports,server_last=True,exit_order=order,localization_actions=filters),
    RegisterEventHandler(OnProcessIO(on_stderr=on_output,on_stdout=on_output)),
    RegisterEventHandler(OnProcessExit(on_exit=on_exit)),*names]))
service.run()
elapsed = time.monotonic()-start
print('Elapsed',elapsed,'statuses',codes,flush=True)
assert exits[-2:]==[('sim','ports'),('sim','gzserver')]
for robot in launch.ROBOT_DOMAINS:
    assert [name for r,name in exits if r==robot]==[*order,'ekf','imu_filter','raw_imu']
assert [name for r,name in exits if r=='central']==central
assert len(codes)==len(names) and not any(codes.values()) and elapsed<5
