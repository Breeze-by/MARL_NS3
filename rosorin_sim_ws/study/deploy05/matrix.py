"""Run the V4-derived deployment comparison from the host.
Each lane is sequential. Parallel lanes use distinct simulator and ROS domains.
"""
from pathlib import Path
import csv
import sys
import time

from study.deploy05.run import HERE, run

# Nominal 3x3; paired stress arms on seed indices 2 (mild), 3 (combo).
# The same active dynamic protection, radio and vehicle settings are used.
LANES={
    61: ('x1','w1','z1','x2','z3','w2','mild-x2','combo-z3','combo-w3'),
    51: ('x3','w3','z2','mild-z2','mild-w2','combo-x3'),
}


def main(batch,domain):
    if not batch.isalnum():
        raise ValueError('Choose a new ID')
    entries=[]
    for treatment in LANES[domain]:
        profile,_,slot=treatment.rpartition('-')
        entries.append(dict(name=batch+'-'+treatment,domain=domain,slot=slot,
            profile=profile or 'nominal',sil=True,budget=120,fault='none',cores=0,field=True))
    with (HERE/f'{batch}-{domain}.csv').open('x',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(entries[0]))
        writer.writeheader()
        writer.writerows(entries)
    for job in entries:
        run(**job)


if __name__=='__main__':
    main(sys.argv[1],int(sys.argv[2]))
