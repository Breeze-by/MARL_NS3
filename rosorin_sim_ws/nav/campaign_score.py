"""Post-stop scoring of map receipts from nav.fleet. No ROS nodes or control outputs."""
from collections import Counter
import gzip
import json
from pathlib import Path
import sys

import numpy as np

from nav.fleet_frontier import merge
from nav.scenes import ROOT, scene
from tools.analyze_t95_views import load_reference, measure
from workspace.gz01.metrics import sample_received


def score(out):
    out = Path(out)
    exits = json.loads((out/'exit.json').read_text())
    if 'gazebo' not in exits or not all(isinstance(code,int) for code in exits.values()):
        raise ValueError('Expected closed launch processes before scoring')
    order = json.loads((out/'order.json').read_text())
    trial = json.loads((out/'trial.json').read_text())
    end = trial['end']
    starts = {int(i):xy for i,xy in order['starts'].items()}
    cfg = scene(order['case'])
    ref, edges = load_reference(cfg['world_path'], ROOT/'assets/gazebo_models',
                                [(r['x'],r['y']) for r in cfg['robots']])
    if (int(ref.reference_free.sum()) != round(cfg['reference_area_m2']/ref.resolution**2)
            or edges != cfg['reference_boundary_connections']):
        raise ValueError('Reference differs from the original scene')
    # The pilot records first team readiness in trial.start. Use the actual
    # source stamp of the first rotate, never the later on-car receipt.
    start = None
    expected = []
    with (out/'deliveries.jsonl').open() as stream:
        for line in stream:
            _,sent,_,rx,src,dst,kind,_ = json.loads(line)
            if src==0 and kind=='rotate' and sent<=end:
                start = sent if start is None else min(sent,start)
            if dst==0 and kind=='map' and rx<=end:
                expected.append((rx,src))

    grids,curve = {},[]
    prev = -1
    baseline = None

    def observe(index,t,i):
        cells,_,origin,res = merge(grids,starts)
        metrics = measure(sample_received(cells,res,(*origin,0.),ref),ref)
        curve.append(dict(receipt_index=index,receipt_ns=t,robot=i,
                          elapsed_sim_s=max(0,t-start)/1e9,
                          source_ns={k:m['stamp'] for k,m in grids.items()},**metrics))

    with gzip.open(out/'maps.jsonl.gz','rt') as stream:
        count = 0
        for seq,line in enumerate(stream):
            t,i,msg = json.loads(line)
            if t<prev or msg['type']!='map' or i not in starts:
                raise ValueError(f'Unexpected map receipt {seq}')
            prev = t
            if t>end:
                continue
            if seq>=len(expected) or expected[seq]!=(t,i):
                raise ValueError(f'Missing or reordered map receipt {seq}')
            count+=1
            if start is None:
                continue
            if baseline and t>start:
                observe(*baseline)
                baseline = None
            msg['cells'] = np.asarray(msg['cells'],dtype=np.int16)
            grids[i]=msg
            if grids.keys()==starts.keys():
                if t<=start:
                    baseline = (seq,t,i)
                else:
                    observe(seq,t,i)
    if count!=len(expected):
        raise ValueError('Capture and application ledger disagree')
    if baseline:
        observe(*baseline)

    valid = [r for r in curve if r['map_quality_valid']]
    def first(level):
        return next((r['elapsed_sim_s'] for r in valid if r['coverage']>=level),None)

    rejected = Counter(w for r in curve if not r['map_quality_valid']
                       for w in (r['map_quality_warnings'] or ['insufficient_occupied_evidence']))
    status = ('missing_data' if not valid else 'reached' if first(.98) is not None else 'not_reached')
    report = dict(case=order['case'],reason=trial['reason'],start_ns=start,end_ns=end,
                  trial_start_ns=trial['start'],process_exit=exits,reference_cells=int(ref.reference_free.sum()),
                  receipts=count,samples=len(curve),quality_valid_samples=len(valid),
                  full_quality=bool(curve) and len(valid)==len(curve),quality_rejections=rejected,
                  status=status,T95_s=first(.95),T98_s=first(.98),
                  last_valid_coverage=valid[-1]['coverage'] if valid else None,
                  max_valid_coverage=max((r['coverage'] for r in valid),default=None),curve=curve)
    (out/'coverage.json').write_text(json.dumps(report,allow_nan=False)+'\n')
    return report


if __name__=='__main__':
    result=score(sys.argv[1])
    print(json.dumps({k:v for k,v in result.items() if k!='curve'}))
