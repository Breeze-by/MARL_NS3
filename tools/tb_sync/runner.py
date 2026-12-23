"""Offline ns-3 time-resolution experiment. Never starts ROS, Gazebo or a robot."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import resource
import subprocess
import time
import zlib

from tools.exp02.run import file_bindings
from tools.tb_t98.protocol import HEADER
from tools.tb_wifi.calibrate import PAIR, XYZ, DRAIN, END, WORKER
from tools.tb_wifi.radio import ROOT, artifacts, profile
from . import inputs


OUT = ROOT/'local-runs/tbsync22'
TABLE = ROOT/'results/tb-wifi/attempts.csv'
PLAN = OUT/'plan.json'
MS = 1_000_000
TICK = 10*MS
LEFT, RIGHT, TAIL = 24950*MS, 26100*MS, 26500*MS
XYZ_NAMES = [f'tb{i}_{k}' for i in (1,2,3) for k in 'xyz']
ARMS = ('good','poor','weak')
# (timestamp quantum, worker step). q10 uses the exact recorded steps,
# including occasional skipped R92 samples. Each finer step is a subdivision.
MODES = dict(q10=(TICK,TICK),fixed1=(TICK,MS),q5=(5*MS,5*MS),
             q1=(MS,MS),fine=(1,MS),fixed5=(TICK,5*MS),fine10=(1,TICK))
VARIANTS = dict(clip=list(MODES),full=list(MODES)[:5])


def read(path):
    return json.loads(path.read_bytes())


def write(path,obj):
    with path.open('x') as stream:
        json.dump(obj,stream,indent=2,allow_nan=False)
        stream.write('\n')


def binding():
    return file_bindings([Path(__file__).resolve(),Path(inputs.__file__).resolve(),TABLE,*artifacts()])


def plan():
    with TABLE.open() as source:
        runs = [r for r in csv.DictReader(source)
                if r['arm'] in ARMS and r['used_with_supplement']=='True']
    runs.sort(key=lambda x:int(x['main_position']))
    stamp = binding()
    keys = ('task','case','block','arm','session','physics_seed','main_position')
    orders = []
    for row in runs:
        order = {k:int(row[k]) if k in keys[-3:] else row[k] for k in keys}
        case = ROOT/'local-runs'/row['task']/row['case']
        ready = read(case.parent/'ready'/f'{case.name}.json')
        config = profile(order['arm'],order['physics_seed'],order['session'])
        originals = ready['exp02']['source_bindings']
        if (row['qualified']!='True' or row['stability_verified']!='True' or
                ready['tb_wifi']!=config or any(originals[rel(p)]!=stamp[rel(p)] for p in artifacts())):
            raise ValueError(f'{case}: unverified original radio configuration')
        orders.append(dict(order,config=config))
    if [sum(r['arm']==a for r in runs) for a in ARMS]!=[19,19,18] or len({r['task'] for r in runs})!=56:
        raise ValueError('Unexpected cohort')
    OUT.mkdir(exist_ok=True)
    write(PLAN,dict(created_utc=datetime.now(timezone.utc).isoformat(),binding=stamp,
        source=rel(TABLE),arms=ARMS,cases=orders,modes=MODES,variants=VARIANTS,
        clip_window_ns=[LEFT,RIGHT],clip_tail_ns=TAIL,
        scope='Offline, original ordered inputs. Clip has no other MR3 traffic. Full uses '
              'exact replay.bin frames plus length-preserving zero payloads elsewhere. '
              'Fixed variants preserve original admission time. All projection uses floor. '
              'Hold original endpoint positions within each original step. No policy or motion replay.'))
    print(f'{len(orders)} cases. {PLAN}')


def rel(path):
    return str(path.relative_to(ROOT))


def trajectory(case,batches,scope):
    if scope=='full':
        return batches
    # Reproduce background and positions from time zero, without introducing
    # unrecorded MR3 bytes before or after the short excerpt.
    genuine = {t:(xyz,fs) for t,xyz,fs in batches}
    result=[]
    with (case/'wifi/mobility.csv').open() as src:
        for row in csv.DictReader(src):
            t=int(row['step_ns'])
            xyz=tuple(float(row[k]) for k in XYZ_NAMES)
            frames=[]
            if t in genuine:
                pos,group=genuine.pop(t)
                if pos!=xyz:
                    raise ValueError('Original worker and motion record disagree')
                frames=[f for f in group if LEFT<=f[0]<RIGHT]
            result.append((t,xyz,frames))
            if t>=RIGHT+3000*MS:
                break
    if genuine or result[-1][0]<TAIL:
        raise ValueError('Incomplete clip trajectory')
    return result


def project(batches,variant,start,end):
    """Keep same-time boundary admissions on their original side of the
    step. A projected packet beyond that boundary rolls to the next step.
    Every original batch keeps exactly its original XYZ throughout.
    """
    quantum,step = MODES[variant]
    held=[]
    previous=0
    for target,xyz,frames in batches:
        for original,mapped,body in frames:
            if not previous<=original<=target:
                raise ValueError('Off-grid source batch')
            if not start<=original<end:
                mapped=original
            if not original<=mapped<original+TICK:
                raise ValueError('Out-of-cell mapping')
            t=original if quantum==TICK else mapped//quantum*quantum
            held.append((t,original,mapped,body))
        cuts=[]
        if variant!='q10' and previous<end and target>start:
            t=max(previous+step,start)
            while t<target and t<=end:
                cuts.append(t)
                t+=step
        cuts.append(target)
        for bound in cuts:
            n=0
            while n<len(held) and held[n][0]<=bound:
                n+=1
            yield bound,xyz,held[:n]
            held=held[n:]
            previous=bound
    if held:
        raise ValueError('Unsubmitted frames at end of trajectory')


def compare_original(case,folder):
    """Only substituted application bytes may differ. No tolerance on times."""
    count=0
    with (case/'wifi/txrx.csv').open() as orig,(folder/'txrx.csv').open() as new:
        for i,(a,b) in enumerate(zip(orig,new,strict=True)):
            if a.rsplit(',',1)[0]!=b.rsplit(',',1)[0]:
                raise ValueError(f'First native delivery divergence at row {i}')
            count=i
    with (case/'wifi/ticks.csv').open() as orig,(folder/'ticks.csv').open() as new:
        for i,(a,b) in enumerate(zip(orig,new,strict=True)):
            if a!=b:
                raise ValueError(f'First radio counter divergence at row {i}')
    return dict(rx_records=count,tick_records=i)


def run_worker(folder,record,batches):
    cfg=record
    command=[WORKER,cfg['worker_mode'],str(cfg['seed']),str(cfg['session']),folder]
    drain=cfg['drain_at_ns']
    pending={}
    frames=business=volume=exact=exact_bytes=received=steps=last_id=last_target=0
    start=time.monotonic()
    cpu=resource.getrusage(resource.RUSAGE_CHILDREN)
    with (folder/'admission.csv').open('x',newline='') as ledger, \
            (folder/'steps.csv').open('x',newline='') as positions, \
            (folder/'worker.log').open('xb') as errors, \
            subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=errors) as child:
        logged=csv.writer(ledger)
        moved=csv.writer(positions)
        logged.writerow(['id','flow','original_ns','interpolated_ns','admit_ns','bytes','crc32','source',
                         'submit_step_ns','return_step_ns','rx_ns'])
        moved.writerow(['target_ns','drain','frames',*XYZ_NAMES])
        def step(target,xyz,group):
            nonlocal frames,business,volume,exact,exact_bytes,received,steps,last_id,last_target
            draining=drain>=0 and last_target>=drain
            moved.writerow([target,int(draining),len(group),*xyz])
            child.stdin.write(PAIR.pack(target | (DRAIN if draining else 0),len(group))+XYZ.pack(*xyz))
            for t,original,interpolated,body in group:
                fields=HEADER.unpack_from(body)
                session,flow,ident=fields[5:8]
                if session!=cfg['session'] or last_id and ident!=last_id+1:
                    raise ValueError('Wrong MR3 session or nonsequential ID')
                last_id=ident
                source='exact'
                expected=HEADER.size+fields[-1]
                if len(body)==HEADER.size and cfg['scope']=='full':
                    source='length'
                    body+=bytes(fields[-1])
                elif len(body)==expected:
                    exact+=1
                    exact_bytes+=expected
                else:
                    raise ValueError('Invalid original MR3 length')
                pending[ident]=((ident,flow,original,interpolated,t,expected,zlib.crc32(body),source,target),body)
                child.stdin.write(PAIR.pack(t,expected)+body)
                frames+=1
                business+=int(fields[2]!=0)
                volume+=expected
            child.stdin.flush()
            end,n=PAIR.unpack(child.stdout.read(PAIR.size))
            if end!=target or n>len(pending):
                raise ValueError('Unexpected horizon or number of completions')
            for _ in range(n):
                stamp,size=PAIR.unpack(child.stdout.read(PAIR.size))
                delivered=child.stdout.read(size)
                ident=HEADER.unpack_from(delivered)[7]
                row,expected=pending.pop(ident)
                if delivered!=expected or not row[4]<=stamp<=target:
                    raise ValueError('Corrupt or mistimed receive')
                logged.writerow((*row,target,stamp))
                received+=1
            last_target=target
            steps+=1
        try:
            if PAIR.unpack(child.stdout.read(PAIR.size))!=(0,0):
                raise ValueError('Missing READY')
            for target,xyz,group in project(batches,cfg['variant'],cfg['start_ns'],cfg['end_ns']):
                step(target,xyz,group)
                if cfg['scope']=='clip' and target>=TAIL and not pending:
                    break
            deadline=last_target+3000*MS
            while cfg['scope']=='full' and pending and last_target<deadline:
                step(last_target+TICK,xyz,[])
            for row,_ in pending.values():
                logged.writerow((*row,None,None))
            child.stdin.write(PAIR.pack(last_target,END))
            child.stdin.close()
            if child.wait(timeout=20):
                raise RuntimeError(f'Worker failed, see {errors.name}')
        finally:
            if child.poll() is None:
                child.kill()

    u=resource.getrusage(resource.RUSAGE_CHILDREN)
    elapsed=time.monotonic()-start
    native=read(folder/'summary.json')
    if (native['frames_in']!=frames or native['frames_out']!=received or native['bytes_in']!=volume
            or native['final_ns']!=last_target or native['mode']!=cfg['worker_mode']
            or native['seed']!=cfg['seed'] or native['session']!=cfg['session']
            or any(native[k]!=cfg['config'][k] for k in ('offset_ns','power_dbm','mcs','loss_db','load_mbps'))
            or native['clean']!= (not pending)):
        raise ValueError('Native inputs or receipt counts do not match replay')
    record.update(frames=frames,business=business,delivered=received,bytes=volume,
                  exact_frames=exact,exact_bytes=exact_bytes,final_ns=last_target,
                  steps=steps,unreceived=len(pending),wall_s=elapsed,
                  worker_cpu_s=u.ru_utime+u.ru_stime-cpu.ru_utime-cpu.ru_stime)
    if pending:
        raise ValueError(f'{len(pending)} messages missing after bounded drain')


def execute(item,scope,variants):
    task,case_id,arm=item['task'],item['case'],item['arm']
    directory=OUT/scope/task
    case=ROOT/'local-runs'/task/case_id
    missing=[]
    for mode in variants:
        log=directory/mode/'run.json'
        if log.exists():
            old=read(log)
            if old['status']!='verified' or old['config']!=item['config'] or old['variant']!=mode:
                raise ValueError(f'Unverified earlier record: {log}')
        else:
            missing.append(mode)
    if not missing:
        return
    batches,info=inputs.load(case,full=scope=='full')
    if (info['mode'],info['session'],info['seed'])!=(arm,item['session'],item['physics_seed']):
        raise ValueError(f'{task}: mismatched inputs')
    full=scope=='full'
    start,end=(20_000*MS,info['end_ns']) if full else (LEFT,RIGHT)
    batches=trajectory(case,batches,scope)
    for variant in missing:
        folder=directory/variant
        folder.mkdir(parents=True)
        q,step=MODES[variant]
        row=dict(task=task,case=case_id,case_relative=rel(case),arm=arm,block=item['block'],
                 scope=scope,variant=variant,session=item['session'],seed=item['physics_seed'],
                 worker_mode=arm if full else 'replay:'+arm,config=item['config'],
                 quantum_ns=q,step_ns=step,start_ns=start,end_ns=end,
                 drain_at_ns=info['drain_at_ns'] if full else -1,
                 baseline_match=None,input_diagnostics=info,
                 started_utc=datetime.now(timezone.utc).isoformat())
        print('start',scope,task,arm,variant,flush=True)
        try:
            run_worker(folder,row,batches)
            if full and variant=='q10':
                row['baseline_counts']=compare_original(case,folder)
                row['baseline_match']=True
            row.update(status='verified',closed_utc=datetime.now(timezone.utc).isoformat())
        except Exception as error:
            row.update(status='failed',error=str(error))
            write(folder/'run.json',row)
            raise
        write(folder/'run.json',row)
        print('verified',scope,task,arm,variant,row['frames'],row['delivered'],
              round(row['worker_cpu_s'],3),'cpu_s',flush=True)


def run(args):
    spec=read(PLAN)
    if (spec['binding']!=binding() or spec['variants']!=VARIANTS
            or spec['modes']!={k:list(v) for k,v in MODES.items()}):
        raise ValueError('Plan differs from current source or worker')
    if args.action=='pilot':
        for arm in ARMS:
            item=next(c for c in spec['cases'] if c['arm']==arm and c['block']=='w1')
            if arm=='good':
                execute(item,'clip',VARIANTS['clip'])
            execute(item,'full',['q10'])
        return
    for arm in ARMS:
        item=next(c for c in spec['cases'] if c['arm']==arm and c['block']=='w1')
        if read(OUT/'full'/item['task']/'q10'/'run.json')['baseline_match'] is not True:
            raise ValueError(f'{arm}: Await a matching baseline before the batch')
    for arm in ARMS:
        if args.arm and arm!=args.arm:
            continue
        for scope in ('clip','full'):
            if args.scope and scope!=args.scope:
                continue
            selected=[item for item in spec['cases'] if item['arm']==arm]
            with ProcessPoolExecutor(max_workers=args.jobs) as workers:
                jobs=[workers.submit(execute,item,scope,VARIANTS[scope]) for item in selected]
                try:
                    for job in as_completed(jobs):
                        job.result()
                except Exception:
                    for job in jobs:
                        job.cancel()
                    raise


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    sub=cli.add_subparsers(dest='action',required=True)
    sub.add_parser('plan',help='Register the exact source cohort, worker and replay variants')
    sub.add_parser('pilot',help='One clip and the three original full 10 ms controls')
    batch=sub.add_parser('run',help='Process a single arm at a time; reuse completed pilot records')
    batch.add_argument('--arm',choices=ARMS)
    batch.add_argument('--scope',choices=VARIANTS)
    batch.add_argument('--jobs',type=int,default=4,choices=[1,2,3,4])
    args=cli.parse_args()
    OUT.mkdir(exist_ok=True)
    with (OUT/'run.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.action=='plan':
            plan()
        else:
            run(args)


if __name__=='__main__':
    main()

