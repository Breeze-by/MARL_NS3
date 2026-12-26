"""Replay frozen x3 traffic through a private, time-limited ns-3 outage."""
from concurrent.futures import ProcessPoolExecutor
import csv
from multiprocessing import get_context
import os
from pathlib import Path
import struct
import subprocess
import sys

from . import calibrate
from .threshold import prepare, result, ROOT

TASK = 'tbwf23x3'
OUT = ROOT/'local-runs/tbout23'
OUTPUT = ROOT/'results/tb-wifi/outage.csv'
CASES = [(start,duration) for start in (24500,25500)
         for duration in (50,100,200,300,400,500,600,800)]  # simulated milliseconds


def build():
    """Use the existing build recipe with a local copy and two changed event times."""
    OUT.mkdir()
    src = Path(__file__).parent
    code = (src/'wifi-link.cc').read_text()
    for old,new in [
        ('OFFSET+START),&pathLoss,lossDb','OFFSET+std::stoll(std::getenv("OFF_START_NS"))),&pathLoss,lossDb'),
        ('OFFSET+28*SEC),&pathLoss,0.', 'OFFSET+std::stoll(std::getenv("OFF_END_NS"))),&pathLoss,0.')]:
        if code.count(old)!=1:
            raise ValueError(old)
        code = code.replace(old,new)
    (OUT/'wifi-link.cc').write_text('#include <cstdlib>\n'+code)
    recipe = (src/'build.sh').read_text()
    (OUT/'build.sh').write_text(recipe)
    subprocess.run(['bash',OUT/'build.sh',OUT/'native'],cwd=ROOT,check=True)


def execute(case):
    start,duration = case
    directory = OUT/f'{start}-{duration}'
    os.environ['OFF_START_NS'] = str(start*10**6)
    os.environ['OFF_END_NS'] = str((start+duration)*10**6)
    calibrate.WORKER = OUT/'native/wifi-link'
    try:
        calibrate.run(directory,'replay:off',slot['physics_seed'],slot['session'],batches)
    except (struct.error,BrokenPipeError):
        if 'TCP closed unexpectedly' not in (directory/'worker.log').read_text():
            raise
        print(case,'early TCP shutdown',flush=True)


EXTRA = [(start,duration) for start in (24500,25500) for duration in (650,700,750)]

if __name__=='__main__' and sys.argv[1] in ('run','boundary'):
    if sys.argv[1]=='run':
        build()
    slot,batches = prepare(TASK)
    with ProcessPoolExecutor(max_workers=2,mp_context=get_context('fork')) as pool:
        list(pool.map(execute,CASES if sys.argv[1]=="run" else EXTRA))
elif __name__=='__main__' and sys.argv[1:]==['summary']:
    slot,batches = prepare(TASK)
    rows = []
    for start,duration in sorted(CASES+EXTRA):
        row = result(TASK,'off',slot,batches,directory=OUT/f'{start}-{duration}',
                     recovery=(start+duration)*10**6)
        rows.append(dict(start_g=start/1000,duration_s=duration/1000,**row))
    with OUTPUT.open('w') as out:
        writer = csv.DictWriter(out,fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
