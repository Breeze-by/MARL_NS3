"""Run a single business process with only its domain identity, inputs and outputs.

Use exec throughout. In particular, the PID seen by the stop supervisor must
remain the PID in the HQ's dispatch/exit evidence.
"""
import ctypes
import json
import os
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.tb_t98.secure_dds import ROOT, security_env
from tools.tb_t98.motion import motion_period_ns
from tools.tb_t98.transport import ROBOT_DOMAINS, TRANSPORT


# Linux mount(2) flags. os.ST_* has the same bit values for the
# inherited nodev/nosuid/noexec restrictions on these bind mounts.
MS_RDONLY, MS_REMOUNT, MS_BIND, MS_REC = 1, 32, 4096, 16384
LIBC = ctypes.CDLL(None, use_errno=True)


def mount(source, target, flags, fs=None):
    if LIBC.mount(os.fsencode(source), os.fsencode(target), fs, flags, None):
        n = ctypes.get_errno()
        raise OSError(n, os.strerror(n), str(target))


def isolate(role, argv):
    domain = 91 if role == 'central' else ROBOT_DOMAINS[role]
    case = Path(os.environ['BASE01_RUN_DIR'])
    config = Path(os.environ['EXP02_READY'])
    data = json.loads(config.read_text())
    suffix = 'business' if role == 'central' else role
    if (config != case.parent/'prepared'/f'{case.name}.{suffix}.json'
            or int(os.environ['ROS_DOMAIN_ID']) != domain
            or data['tb_t98']['transport'] != TRANSPORT
            or str(data['network']['session_id']) != os.environ['NET01_SESSION_ID']
            or (role != 'central' and data['robot']['name'] != role)):
        raise RuntimeError('Wrong endpoint, session, or calibration')

    os.environ.update(security_env(ROOT, domain), HOME='/root', ROS_LOG_DIR='/tmp/log')
    for key in ('NET01_SOCKET','NET01_A0_SAFETY_SOCKET','GAZEBO_MASTER_URI','DISPLAY','XAUTHORITY'):
        os.environ.pop(key, None)
    root = Path(tempfile.mkdtemp(dir='/tmp'))
    mount('tmpfs', root, 0, b'tmpfs')

    def expose(path, *, at=None, writable=False):
        path = Path(path)
        target = root / (Path(at) if at else path).relative_to('/')
        target.parent.mkdir(parents=True, exist_ok=True)
        if path.is_dir():
            target.mkdir(exist_ok=True)
        else:
            target.touch()
        # Recursive bind preserves the read-only task SLAM overlays in BASE.
        mount(path, target, MS_BIND | (MS_REC if path.is_dir() else 0))
        if not writable:
            attrs = os.statvfs(target).f_flag & (os.ST_NODEV | os.ST_NOSUID | os.ST_NOEXEC)
            mount(path, target, MS_BIND | MS_REMOUNT | MS_RDONLY | attrs)

    for name in ('usr','opt','etc','sys/devices/system/cpu','project/workspace/build',
                 'project/workspace/install','project/workspace/src',
                 'mnt/net01','mnt/tools/tb_t98','proc/cpuinfo','proc/meminfo'):
        expose('/'+name)
    for name in ('bin','lib','lib64','sbin'):
        (root/name).symlink_to('usr/'+name)
    for name in ('null','zero','urandom','random'):
        expose('/dev/'+name, writable=True)
    for name in ('dev/shm','root','tmp/log'):
        (root/name).mkdir(parents=True)
    expose('/proc/'+str(os.getpid()))
    (root/'proc/self').symlink_to(str(os.getpid()))
    # Fast DDS peers on the same host would otherwise negotiate SHM even
    # though /dev/shm is private to each sandbox. Use secure local UDP.
    (root/'tmp/dds.xml').write_text("""<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>local_udp</transport_id>
<type>UDPv4</type><interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
</transport_descriptor></transport_descriptors>
<participant profile_name="isolated" is_default_profile="true"><rtps>
<userTransports><transport_id>local_udp</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports></rtps></participant></profiles>""")
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = '/tmp/dds.xml'
    os.environ['ROS_LOCALHOST_ONLY'] = '0'  # The profile explicitly restricts UDP to loopback.
    expose(config)
    expose(ROOT/str(domain))

    # The trusted recorder can inspect the outputs; each endpoint sees only
    # its own directory at the canonical path. No other live run is mounted.
    private = case/'endpoints'/role
    private.mkdir(parents=True, exist_ok=True)
    links = []
    if role == 'central':
        for name in ('mnt/net01d/health','mnt/workspace','mnt/net01e/controller','mnt/policy','mnt/runs/selection.json',
                     'mnt/runs/formal-01','tmp/rl02-python'):
            expose('/'+name)
        for package in ('exp02','exp03','exp04','exp05','tb_compare'):
            expose('/mnt/tools/'+package)
        if '--run-dir' in argv:
            expose(os.environ['EXP02_WORKORDER'])
            expose(Path(os.environ['NET01_TIME_CONTROL_DIRECTORY'])/'ack.sock')
            links = ['controller']
        elif '--scene' in argv:
            links = ['peer-geometry-producer.json','peer-keepout.jsonl','peer-recording-saved.json',
                     'bound-mask-recording-saved.json','bound-mask-publications.jsonl',
                     'bound-peer-tf-calls.jsonl','health-trace.json']
        else:
            links = ['shared-navigation-map-publication.jsonl']
            if motion_period_ns(data['tb_t98']):
                if argv[1:3] != ['-B','/mnt/net01/shared_navigation_map.py']:
                    raise ValueError('Unexpected shared map publisher')
                argv[2] = '/mnt/tools/tb_t98/map_identity.py'
    else:
        os.environ.pop('NET01_TIME_CONTROL_DIRECTORY', None)
        if '--robot' in argv:
            links = [f'shared-navigation-relay-{role}.jsonl']
    for name in links:
        (case/name).symlink_to(private.relative_to(case)/name)
    expose(private, at=case, writable=True)
    for i, option in enumerate(argv):
        if option == '--params-file':
            path = Path(argv[i+1])
            if path.parent != Path('/tmp') and path != case/f'slam_{role}.yaml':
                raise ValueError(f'Unexpected parameter file {path}')
            expose(path)

    os.chroot(root)
    os.chdir('/mnt')
    os.execv('/usr/bin/setpriv', ['setpriv', '--bounding-set=-all', '--no-new-privs', *argv])


if __name__ == '__main__':
    if sys.argv[1] == '--isolated':
        isolate(sys.argv[2], sys.argv[3:])
    else:
        os.execv('/usr/bin/unshare', ['unshare', '-Urmi', '--propagation', 'private',
                 sys.executable, '-B', __file__, '--isolated', *sys.argv[1:]])

