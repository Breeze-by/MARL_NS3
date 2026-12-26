"""Replay the x3 prefix through the first actual mask timeout, changing only attenuation."""
import csv
import sys

from . import calibrate
from .threshold import NS, OUT, ROOT, OUTPUT, ONLINE_EXE, prepare, result

TASK = 'tbth23x23'
STOP = 32_010_000_000
MODES = ('attenuation:23','attenuation:22','good')


def arrivals(path):
    with (path/'txrx.csv').open() as stream:
        return {int(r['id']):int(r['rx_ns']) for r in csv.DictReader(stream)
                if int(r['rx_ns'])<=STOP}


if __name__=='__main__':
    action, = sys.argv[1:]
    if action not in ('run','summary'):
        raise ValueError('Expected run or summary')
    slot,batches = prepare(TASK,STOP)
    calibrate.WORKER = ONLINE_EXE
    original = arrivals(ROOT/'local-runs'/TASK/slot['identity']/'wifi')
    rows = []
    for mode in MODES:
        directory = OUT/TASK/mode
        if action=='run':
            calibrate.run(directory,'replay:'+mode,slot['physics_seed'],slot['session'],batches)
        actual = arrivals(directory)
        if mode==MODES[0] and original!=actual:
            raise ValueError('Original receive IDs and times were not reproduced')
        row = result(TASK,mode,slot,batches,end=STOP)
        row['all_receipts_through_stop'] = len(actual)
        row['mask35768_rx_g'] = actual[35768]/NS if 35768 in actual else None
        rows.append(row)
    with OUTPUT.with_name('incident.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
