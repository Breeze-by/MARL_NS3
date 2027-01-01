"""Launch the integrated three-car matrix. Run from rosorin_sim_ws on the host."""
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time

BASE=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
SEEDS={'x':[1391281982,71534318,1046384817],
       'w':[620293406,532638113,434091983],
       'z':[431249825,1581863317,1924404388]}


def run(row):
    slot=row['id']
    domain=row['domain']
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain),GAZEBO_MASTER_URI=f'http://127.0.0.1:115{domain}',
             ROSORIN_SIM_CONTROL='fresh',ROSORIN_FLEET='1',ROSORIN_FLEET_STOP='1')
    module='study.campaign03.integrated'
    args=['./ros.sh','xvfb-run','-a','python3','-B','-m',module,'explore',
          '--rate','1','--map',row['map'],'--seed',str(row['seed']),'--wifi-seed',str(row['wifi']),
          '--budget','120','--wmm','--out','/media/study/campaign03/'+slot]
    if row.get('local20'):
        args.append('--local20')
    if row.get('refresh'):
        args.append('--refresh')
    if slot.startswith('radial-'):
        args.append('--radial')
    with (HERE/(slot+'.log')).open('x') as log:
        code=subprocess.run(args,cwd=BASE,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    result=dict(id=slot,code=code,exit_wall=time.time())
    with (HERE/'status.jsonl').open('a') as f:
        print(json.dumps(result),file=f)
    print(result,flush=True)


def main():
    if len(sys.argv) not in (2,3) or not sys.argv[1].isalnum() or (len(sys.argv)==3 and sys.argv[2]!="--refresh"):
        raise SystemExit("Use a new batch identifier")
    batch=sys.argv[1]
    # Pair each W treatment with its radial control at the same host load.
    jobs=[]
    refresh='--refresh' in sys.argv
    layouts=[('w1','x1','r1'),('z2','r2','w2'),('r3','w3','z3'),('x2','z1','x3')]
    # First reproduce the two W targets and Z overrun, then cover all other seeds.
    if refresh:
        layouts=[('w1','z2','w2'),('x3','w3','x2'),('x1','z1','z3')]
    for layout in layouts:
        for i,slot in enumerate(layout):
            key='w' if slot[0]=='r' else slot[0]
            k=int(slot[1])-1
            idx=('radial-' if slot[0]=='r' else '')+batch+'-'+key+slot[1]
            jobs.append(dict(id=idx,map=key,seed=SEEDS[key][k],wifi=41001+k,domain=94+i,refresh=refresh))
    launch(batch+'-schedule.csv',jobs)


def launch(schedule,jobs):
    with (HERE/schedule).open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(jobs[0]))
        w.writeheader()
        w.writerows(jobs)
    for k in range(0,len(jobs),3):
        with ThreadPoolExecutor(max_workers=3) as pool:
            tasks=[]
            for job in jobs[k:k+3]:
                if tasks:
                    time.sleep(4)
                tasks.append(pool.submit(run,job))
            for task in tasks:
                task.result()


if __name__=='__main__':
    main()
