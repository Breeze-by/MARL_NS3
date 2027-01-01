"""Positive control only. One simultaneous first assignment, then regular exploration.
Offline receipt screen: ./ros.sh python3 -B -m study.deploy05.conflict --receipts
"""
import argparse
from collections import Counter
from itertools import combinations
import json
import math
from pathlib import Path
from unittest.mock import patch
import zlib

from nav import campaign, scenes
from nav.campaign import setup as base_setup
from nav.scenes import scene as original_scene
from nav.reobserve import Explorer as RegularExplorer
from nav.finish import fresh
from nav.free_traffic import Traffic, opposing
from nav.traffic import positions, GAP, HORIZON, NS
from study.campaign03.challenge import CASE, MARKS, target
from tools.tb_t98.protocol import HEADER, MAGIC, VERSION
from tools.tb_wifi.radio import PAIR, POSITIONS

HERE=Path(__file__).resolve().parent
CONTROL='simultaneous-observed-first-goals-free-traffic'


def fixture_scene(case):
    if case!=CASE:
        return original_scene(case)
    with patch.object(scenes,'CASES',(*scenes.CASES,CASE)):
        cfg=original_scene(case)
    cfg['robots']=[dict(r,x=x,y=y,yaw=0.) for r,(x,y) in zip(cfg['robots'],MARKS.values(),strict=True)]
    return cfg


def setup(out,args):
    """Install only for an explicitly selected positive-control mission."""
    if args.map!='b' or not args.sil or args.profile!='nominal' or args.fault!='none':
        raise ValueError('This isolated control expects B, SIL and nominal conditions')
    args.challenge=CONTROL
    with patch.object(campaign,'scene',fixture_scene),patch.object(scenes,'scene',fixture_scene):
        return base_setup(out,args)


def audit(out):
    from nav import campaign_score
    from study.campaign03.grade import audit as campaign_audit
    with patch.object(campaign_score,'scene',fixture_scene):
        return campaign_audit(Path(out))


class Explorer(RegularExplorer):
    def __init__(self,starts):
        super().__init__(starts)
        self.begin=None
        self.first=None

    def on_cancel(self,i,seq,now):
        if self.first and self.first.get(i)==seq:
            # Initial requests were not allocated by F1. Dispatch owns the
            # real cancellation acknowledgement and the regular retreat.
            del self.first[i]
            return True
        return super().on_cancel(i,seq,now)

    def step(self,t,states,grids,pending,send,log,*,drain=False,rotate=None,reposition=None):
        if self.first is None:
            if drain:
                return
            if self.begin is None:
                self.begin=t
            if t-self.begin>=5*NS:
                return 'challenge_no_observed_targets'
            if not fresh(t,states,grids):
                return
            planned={i:target(i,self.starts,states,grids[i]) for i in self.starts}
            if any(p is None for p in planned.values()):
                return
            if any(math.dist(a,b)<self.alloc.goal_separation_m for a,b in combinations(planned.values(),2)):
                return
            self.first={}
            log.append([t,0,'challenge_begin',planned])
            for i,point in planned.items():
                send(i,*point)
                self.first[i]=pending[i]
            return
        if self.first:
            if drain:
                return
            for i,seq in list(self.first.items()):
                s=states[i]
                if s['seq']==seq and s['status'] not in ('pending','active'):
                    log.append([t,i,'challenge_terminal',seq,s['status']])
                    del self.first[i]
                    del pending[i]
            if self.first:
                return
        if self.begin is not None:
            self.begin=None
            log.append([t,0,'challenge_end'])
        return super().step(t,states,grids,pending,send,log,drain=drain,
                            rotate=rotate,reposition=reposition)


def captured_states(path):
    """The worker archives only a time slice. Ignore the mobility truth fields."""
    found={}
    with path.open('rb') as f:
        while batch:=f.read(PAIR.size):
            _,count=PAIR.unpack(batch)
            f.read(POSITIONS.size)
            for _ in range(count):
                _,size=PAIR.unpack(f.read(PAIR.size))
                raw=f.read(size)
                magic,v,_,src,dst,_,_,key,_,_,_,stamp,n=HEADER.unpack_from(raw)
                if (magic,v,n)!=(MAGIC,VERSION,size-HEADER.size):
                    raise ValueError('Unexpected MR3 header')
                if dst==0:
                    msg=json.loads(zlib.decompress(raw[HEADER.size:]))
                    if msg['type']=='state':
                        found[key]=src,stamp,msg
    return found


def screen(out):
    tr=json.loads((out/'trial.json').read_text())
    stats=Counter(runs=1,early=sum(e[2]=='early_conflict' for e in tr['events']),
                  early_side=sum(e[2]=='early_side' for e in tr['events']))
    payload=captured_states(out/'wifi/replay.bin')
    order=json.loads((out/'order.json').read_text())
    starts={int(k):v for k,v in order['starts'].items()}
    traffic=Traffic(starts)
    goals={(e[1],e[3]):(e[0],e[4:6]) for e in tr['events'] if e[2]=='sent'}
    states={}
    last_check=0
    with (out/'deliveries.jsonl').open() as f:
        for key,sent,_,t,src,dst,kind,_ in map(json.loads,f):
            if kind!='state' or key not in payload or not tr['start']<=t<=tr['end']:
                continue
            i,stamp,s=payload[key]
            if (i,stamp,dst)!=(src,sent,0):
                raise ValueError('Payload and application receipt disagree')
            states[i]=s
            stats['state_receipts']+=1
            if len(states)!=3 or t<last_check+100_000_000:
                continue
            last_check=t
            stats['sampled']+=1
            traffic.now=t
            traffic.pending={i:s['seq'] for i,s in states.items() if s['status']=='active'}
            if any((i,seq) not in goals for i,seq in traffic.pending.items()):
                continue
            traffic.goals={i:(seq,*goals[i,seq]) for i,seq in traffic.pending.items()}
            paths=traffic.paths(states)
            if not paths or len(paths)<2:
                continue
            stats['path_samples']+=1
            pos=positions(starts,states)
            for a,b in combinations(sorted(paths),2):
                if math.dist(pos[a],pos[b])>GAP+2*HORIZON:
                    stats['distant_pairs']+=1
                    if opposing(paths[a],paths[b]) is not None:
                        stats['opposing']+=1
    stats['with_state_receipts']=int(bool(stats['state_receipts']))
    return stats


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--receipts',action='store_true')
    mode.add_argument('--audit',type=str)
    args=parser.parse_args()
    if args.receipts:
        total=Counter()
        for exit_path in sorted(HERE.glob('*.exit')):
            host=json.loads(exit_path.read_text())
            out=exit_path.with_suffix('')
            if not host['sil'] or not (out/'trial.json').exists() or not (out/'exit.json').exists():
                continue
            if json.loads((out/'order.json').read_text()).get('challenge'):
                continue
            stats=screen(out)
            total.update(stats)
            print(out.name,dict(stats))
        print('TOTAL',dict(total))
    else:
        from study.deploy05.grade import audit as validate
        print(validate(HERE/args.audit))
