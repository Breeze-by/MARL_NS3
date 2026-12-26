"""Review a closed roaming audit failure on the same run, without replacing it."""
import json
from pathlib import Path
import sys

from tools.tb_hold import audit as hold_audit
from tools.tb_stable.__main__ import witness
from tools.tb_t98.baseline import read,run
from tools.tb_wifi import radio
from . import study


def review(task):
    study.install()
    plan = read(task/'plan.json')
    slot, = plan['slots']
    name = slot['identity']
    case = task/name
    filename = name+'.json'
    original = read(task/'comm-audit'/filename)
    ready = read(task/'ready'/filename)
    audit = read(task/'audit'/filename)
    mode,seed = plan['tb_wifi']['mode'],slot['physics_seed']
    profile = radio.online_profile(mode,seed,slot['session'])
    reviews = {'Unexpected native association history':'association-history-v1',
               'No corresponding over-air TCP byte':'in-flight-segment-v1'}
    kind = next((v for k,v in reviews.items() if original.get('error','').startswith(k)),None)
    if (original['state']!='FAILED' or not kind
            or any(d['tb_wifi']!=profile for d in (plan,ready,original))
            or any((d['case'],d['session'])!=(name,slot['session']) for d in (audit,original))
            or original['tb_comm']!=ready['tb_comm'] or audit['fixed_seeds']!=ready['fixed_seeds']):
        raise ValueError('Not a matching closed roaming audit failure')
    snapshot = task/(name+'-src')
    bound = ready['exp02']['source_bindings']
    changed = ('tools/tb_roam/audit.py','tools/tb_roam/study.py')
    for key in changed:
        if run.digest(snapshot/key)!=bound[key]:
            raise ValueError(f'Original audit snapshot mismatch: {key}')
    if not run.file_bindings(radio.online_artifacts()).items()<=bound.items():
        raise ValueError('Changed two-AP worker or libraries')
    record = dict(original,original_state=original['state'],review=kind,
                  original_path=run.relative(task/'comm-audit'/filename),snapshot=run.relative(snapshot),
                  review_sources=run.file_bindings([Path(__file__).resolve(),*(radio.ROOT/k for k in changed)]))
    record['original_error'] = record.pop('error')
    try:
        evidence = study.verify(case,mode,seed)
        evidence['stability'] = witness(case,seed)
        ages = hold_audit.evidence(case,audit)
        record.update(state='VERIFIED',evidence=evidence,limits=ages)
    except Exception as exc:
        record.update(state='FAILED',error=str(exc))
    path = task/'comm-review'/filename
    path.parent.mkdir(exist_ok=True)
    with path.open('x') as stream:
        json.dump(record,stream,indent=2,allow_nan=False)
    if record['state']=='FAILED':
        raise ValueError(record['error'])
    print(path,record['state'],evidence['business'],evidence['air']['e2e']['status'])


if __name__=='__main__':
    review(radio.ROOT/'local-runs'/sys.argv[1])
