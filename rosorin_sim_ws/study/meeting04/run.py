"""Launch isolated triplets, preserving every attempt. Host Python only."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import csv
import os
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def execute(job):
    domain=job['domain']
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain),GAZEBO_MASTER_URI=f'http://127.0.0.1:115{domain}',
             ROSORIN_SIM_CONTROL='fresh',ROSORIN_FLEET='1',ROSORIN_FLEET_STOP='1')
    args=['./ros.sh','xvfb-run','-a','python3','-B','-m',job['module'],'--wmm','--budget','200',
          '--seed',str(job['seed']),'--wifi-seed',str(job['wifi']),'--out','/media/study/meeting04/'+job['id']]
    if job.get('original_bay'):
        args.append('--original')
    if job['variant']!='original':
        args[args.index(job['module']):args.index(job['module'])+1]=[
            'study.meeting04.variants',job['module'],job['variant']]
    with (HERE/(job['id']+'.log')).open('x') as f:
        code=subprocess.run(args,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
    (HERE/(job['id']+'.exit')).write_text(str(code)+'\n')
    print(job['id'],code,flush=True)


if __name__=='__main__':
    batch,method,start=sys.argv[1:]
    module={'b6':'study.campaign03.challenge6','reserve':'study.meeting04.reserve','observe':'study.meeting04.observe'}[method]
    if not batch.isalnum():
        raise SystemExit('Use a new batch identifier')
    variants=('offset','deep','narrow') if start=='4' else ('original',)*3
    jobs=[dict(variant=variants[i],id=f'{batch}-{n}',module=module,seed=2026124101+n,wifi=41000+n,domain=94+i)
          for i,n in enumerate(range(int(start),int(start)+3))]
    with (HERE/(batch+'.csv')).open('x',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(jobs[0]))
        writer.writeheader()
        writer.writerows(jobs)
    with ThreadPoolExecutor(max_workers=3) as pool:
        futures=[]
        for job in jobs:
            if futures:
                time.sleep(4)
            futures.append(pool.submit(execute,job))
        for task in futures:
            task.result()
