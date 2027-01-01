"""One-time witness of the running 06 node and task-only CPU affinity."""
from pathlib import Path
import json,os,re,sys
folder=Path(sys.argv[1])
lib=Path(__file__).resolve().parents[1]/'slam/install'
log=(folder/'nav.log').read_text()
slam=re.search(r'\[multirobot_slam_toolbox_node-\d+\]: process started with pid \[(\d+)\]',log)
pid=int(slam[1])
mapping=Path(f'/proc/{pid}/maps').read_text().splitlines()
evidence={}
files=list(lib.iterdir())
smear=os.getenv('ROSORIN_SMEAR')=='1'
if os.environ.get('ROSORIN_KARTO_FAST')=='1' or folder.name.startswith('check-b'):
    variant='smear' if smear else 'fast'
    files.append(lib.parent/variant/'install/libkartoSlamToolbox.so')
for file in files:
    actual=[line for line in mapping if line.endswith('/'+file.name) and 'r-x' in line]
    if not actual or int(actual[0].split()[4])!=file.stat().st_ino:
        raise ValueError((file,actual))
    evidence[file.name]=actual[0]
affinity={}
for name,child in re.findall(r'\[([^\]]+-\d+)\]: process started with pid \[(\d+)\]',log):
    affinity[name]=sorted(os.sched_getaffinity(int(child)))
expected=list(range(64,72)) if folder.name.startswith('check-b') else [*range(14,20),*range(34,40)]
if smear and os.environ['ROS_DOMAIN_ID']=='88':
    expected=list(range(62,74))
if not all(a==expected for a in affinity.values()):
    raise ValueError(affinity)
report=dict(slam_pid=pid,loaded=evidence,affinity=affinity,
            fixed_gyro='do_bias_estimation=False' in log,
            projections=log.count('ROSOrinSnapshot06 scans='))
(folder/'runtime.json').write_text(json.dumps(report,indent=2)+'\n')
print(pid,len(evidence),report['fixed_gyro'],report['projections'])
