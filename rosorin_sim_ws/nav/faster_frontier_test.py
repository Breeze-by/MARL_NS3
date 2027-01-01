"""Offline test. No ROS graph, no physics, no map reference."""
import gzip
import json
from pathlib import Path
import time
from nav import faster_frontier as fast
from nav.fleet_frontier import Explorer,fleet_allocator
from study.campaign03.width_control import Radial


def inputs(folder):
    saved=json.loads((folder/'received.json').read_text())
    starts,grids,states=({int(i):v for i,v in saved[k].items()} for k in ('starts','grids','states'))
    t=next(e[0] for e in json.loads((folder/'trial.json').read_text())['events'] if e[2]=='decision')
    first={}
    with gzip.open(folder/'maps.jsonl.gz','rt') as stream:
        for line in stream:
            at,i,msg=json.loads(line)
            if at>t: break
            first[i]=msg
    # Only the latest received poses were archived. Keep them identical
    # in both calls; this is a geometry benchmark, not a live replay.
    yield t,states,first,starts
    yield max(s['stamp'] for s in states.values()),states,grids,starts


def run(cls,values):
    t,states,grids,starts=values
    ex=cls(starts)
    start=time.perf_counter()
    row,_,goals=ex.compute(t,states,grids,{})
    elapsed=time.perf_counter()-start
    audit=ex.alloc.exp04_audit
    for stage in row['stages'].values():
        stage.pop('detection_ms')
    row['stages']={r:{k:s[k] for k in ('detected','retained','projected','after_cap')}
                   for r,s in row['stages'].items()}
    return elapsed,(row,goals,[(name,[(c['position'],c['group_id'],c['path_cost_estimate_m'])
              for c in items[:5]]) for name,items in audit.raw.items()])


if __name__=='__main__':
    samples=[(cls,name,data) for cls,name in ((Explorer,'v2-w1'),(Radial,'radial-v2-w1'))
             for data in inputs(Path('study/campaign03')/name)]
    old=[run(cls,data) for cls,name,data in samples]
    fleet_allocator.cache_clear()
    fast.install()
    for (cls,name,data),(before,expected) in zip(samples,old):
        elapsed,actual=run(cls,data)
        print(name,data[0],actual[0]['frontiers'],round(before,4),round(elapsed,4),
              actual==expected,flush=True)
        assert actual==expected
