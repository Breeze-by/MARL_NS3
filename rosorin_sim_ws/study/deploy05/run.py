"""Host launcher. Example: python3 -B -m study.deploy05.run trial 51 x1 nominal --sil"""
import argparse
import csv
import psutil
import json
import os
from pathlib import Path
import subprocess
import time
from study.campaign03.run import SEEDS

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent


def run(name,domain,slot,profile,sil,budget,fault,cores,field=False,repair=False,calibrated=False,cpu_start=0,*,joint=False,stall_ms=0,snapshot=False,radio_test=None,refresh=False,early=False,integrated=False,shared_turn=False):
    if len(slot)!=2 or slot[0] not in 'xwzb' or slot[1] not in '123':
        raise ValueError('Select a map and seed index 1..3')
    key,n=slot[0],int(slot[1])-1
    seed=2026124102+n if key=='b' else SEEDS[key][n]
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain),GAZEBO_MASTER_URI=f'http://127.0.0.1:{11600+domain}',
             ROSORIN_SIM_CONTROL='fresh',ROSORIN_FLEET='1',ROSORIN_FLEET_STOP='1')
    folder=HERE.parent/'deploy06' if joint else HERE
    if joint:
        env['ROSORIN_SLAM_SNAPSHOT']=str(int(snapshot))
    args=['./ros.sh','xvfb-run','-a','python3','-B','-m','study.deploy05.mission','--map',key,
          '--seed',str(seed),'--wifi-seed',str(41001+n),'--budget',str(budget),
          '--profile',profile,'--fault',fault,'--out','/media/study/'+folder.name+'/'+name]
    if integrated:
        env.update(ROSORIN_KARTO_FAST='1',ROSORIN_SMEAR='1')
    if refresh:
        archive=args[-1]
        args=[args[0],'bash','study/deploy06/record.sh',archive,*args[1:-2],'--refresh']
    if shared_turn:
        args.append('--shared-turn')
    if early:
        args.append('--early')
    if joint:
        args.extend(['--joint','--stall-ms',str(stall_ms)])
    if radio_test:
        args.extend(['--radio-test',radio_test])
    if sil:
        args.append('--sil')
    if field:
        args.append('--field')
    if calibrated:
        args.append('--calibrated')
    if repair:
        args.append('--repair')
    allowed=sorted(os.sched_getaffinity(0))
    cores_allowed=allowed[cpu_start:cpu_start+cores] if cores else allowed
    if cores and len(cores_allowed)!=cores:
        raise ValueError('Requested CPUs outside this process affinity')
    if cores:
        args=['taskset','-c',','.join(map(str,cores_allowed))]+args
    if not name.replace('-','').isalnum():
        raise ValueError('Use a new slot name')
    start=time.time()
    with (folder/(name+'.log')).open('x') as f:
        with subprocess.Popen(args,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT) as child, \
                (folder/(name+'.resources.csv')).open('x') as stats:
            writer=csv.writer(stats)
            writer.writerow(('host_s','processes','cpu_s','rss_mib','affinity_cpus'))
            parent=psutil.Process(child.pid)
            controllers={}
            while child.poll() is None:
                elapsed=time.time()-start
                tasks=parent.children(recursive=True)
                cpu=rss=0
                for proc in tasks:
                    try:
                        with proc.oneshot():
                            if refresh and len(controllers)<3 and proc.name().startswith('controller_serv'):
                                controllers[proc.pid]=proc.cpu_affinity()
                            times=proc.cpu_times()
                            cpu+=times.user+times.system
                            rss+=proc.memory_info().rss
                    except psutil.NoSuchProcess:
                        continue
                writer.writerow((elapsed,len(tasks),cpu,rss/2**20,len(cores_allowed)))
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
            code=child.returncode
    result=dict(name=name,domain=domain,slot=slot,profile=profile,sil=sil,budget=budget,fault=fault,
                cores=cores,cpu_start=cpu_start,field=field,repair=repair,calibrated=calibrated,start=start,end=time.time(),code=code)
    if joint:
        result.update(joint=True,stall_ms=stall_ms,snapshot=snapshot,radio_test=radio_test,refresh=refresh)
    if shared_turn:
        result['shared_turn']=True
    if integrated:
        result['integrated']=True
    if early:
        result['early']=True
    if refresh:
        result['controller_affinity']=controllers
    (folder/(name+'.exit')).write_text(json.dumps(result,indent=2))
    print(result,flush=True)
    return code


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('domain',type=int)
    p.add_argument('slot')
    p.add_argument('profile',nargs='?',default='nominal')
    p.add_argument('--sil',action='store_true')
    p.add_argument('--budget',type=int,default=120)
    p.add_argument('--fault',default='none')
    p.add_argument('--field',action='store_true')
    p.add_argument('--calibrated',action='store_true')
    p.add_argument('--repair',action='store_true')
    p.add_argument('--cpu-start',type=int,default=0)
    p.add_argument('--cores',type=int,default=0)
    raise SystemExit(run(**vars(p.parse_args())))
