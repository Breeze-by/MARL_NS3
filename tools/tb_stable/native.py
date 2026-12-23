"""Read-only process library overlays for one Waffle boot namespace."""
import json
import os
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DDS = 'local-runs/tbfix21/dds/libfastrtps.so.2.6.12'
GAZEBO = 'local-runs/tbfix21/gazebo/libgazebo_transport.so.11.10.2'
MOUNTS = {DDS:'/opt/ros/humble/lib/libfastrtps.so.2.6.12',
          GAZEBO:'/usr/lib/x86_64-linux-gnu/libgazebo_transport.so.11.10.2'}
PLANNER = '/opt/ros/humble/lib/nav2_planner/planner_server'
RECORD = 'stable-libraries.json'


def overlay(task, runner):
    shim = task/'shim/bwrap'
    script = shim.read_text()
    site = "            shim = '/mnt/'"
    setup = "        observer.verify_slam_loop_gate()\n"
    text = runner.read_text()
    if script.count(site)!=1 or text.count(setup)!=1:
        raise ValueError('Unknown boot or preflight for library overlays')
    bindings = f"""            for source, target in {MOUNTS!r}.items():
                argv[pos:pos] = ['--ro-bind', str(repo/source), target]
"""
    shim.write_text(script.replace(site,bindings+site))
    runner.chmod(0o644)
    runner.write_text(text.replace(setup,setup+"""        from tools.tb_stable.native import capture
        capture(args.directory,ready['network']['session_id'])
"""))
    runner.chmod(0o444)


def planners(case):
    """Use the existing preflight ps snapshot and the owned launch PID."""
    owners = (case/'owned_processes.jsonl').read_text().splitlines()
    launch, = (str(r['pid']) for r in map(json.loads,owners) if r['role']=='launch')
    result = {}
    for line in (case/'processes.txt').read_text().splitlines():
        fields = line.split()
        if len(fields)>8 and fields[1]==launch and fields[8]==PLANNER:
            robot, = (arg.split('/')[-1] for arg in fields if arg.startswith('__ns:=/'))
            result[robot] = int(fields[0])
    if set(result)!={'tb1','tb2','tb3'}:
        raise ValueError('Missing owned Nav2 planners')
    return result


def mapping(lines, artifact):
    name = Path(artifact).name
    matches = []
    for line in lines:
        fields = line.split(maxsplit=5)
        if len(fields)==6 and 'x' in fields[1] and Path(fields[5]).name==name:
            matches.append(line)
    entry, = matches
    device,inode = entry.split()[3:5]
    major,minor = (int(v,16) for v in device.split(':'))
    expected = (ROOT/artifact).stat()
    if (os.makedev(major,minor),int(inode))!=(expected.st_dev,expected.st_ino):
        raise ValueError(f'Wrong loaded library: {name}')
    return entry


def capture(case, session):
    pids = dict(planners(case),observer=os.getpid())
    loaded = {}
    for role,pid in pids.items():
        entries = Path(f'/proc/{pid}/maps').read_text().splitlines()
        loaded[role] = dict(pid=pid,dds=mapping(entries,DDS))
    with (case/RECORD).open('x') as stream:
        json.dump(dict(session=session,loaded=loaded),stream,indent=2)


def verify(case, session):
    witness = json.loads((case/RECORD).read_bytes())
    owner = json.loads(case.with_name(case.name+'.owned-runner.json').read_bytes())
    pids = dict(planners(case),observer=owner['pid'])
    loaded = witness['loaded']
    if witness['session']!=session or {k:r['pid'] for k,r in loaded.items()}!=pids:
        raise ValueError('Wrong library witness process or session')
    for row in loaded.values():
        mapping([row['dds']],DDS)
    entries = (case/'gzserver.maps').read_text().splitlines()
    loaded['gzserver'] = dict(pid=json.loads((case/'loaded-driver.json').read_bytes())['pid'],
                              dds=mapping(entries,DDS),transport=mapping(entries,GAZEBO))
    return loaded
