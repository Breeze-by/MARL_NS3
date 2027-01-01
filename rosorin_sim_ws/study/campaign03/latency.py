"""Two concurrent repeat cases with a 20 Hz local costmap or --baseline. Host side only."""
import sys
from study.campaign03.run import SEEDS, launch

if __name__=='__main__':
    batch=sys.argv[1] if len(sys.argv)>1 else 'local20'
    if not batch.isalnum():
        raise SystemExit('Use a new batch identifier')
    if sys.argv[2:] not in ([],['--baseline']):
        raise SystemExit('Use a new batch identifier [--baseline]')
    local20='--baseline' not in sys.argv
    cases=[]
    for i,(key,n) in enumerate((('x',3),('z',2))):
        cases.append(dict(id=f'{batch}-{key}{n}',map=key,seed=SEEDS[key][n-1],
                          wifi=41000+n,domain=94+i,refresh=local20,local20=local20))
    launch(batch+'-schedule.csv',cases)
