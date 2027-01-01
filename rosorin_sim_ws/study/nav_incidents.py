"""Align 20 Hz Nav2 warnings with /clock and recorded scan/TF in closed orders.

Run from rosorin_sim_ws: /usr/bin/python3 -B -m study.nav_incidents tbrd30r3 tbrd3004
Output is JSONL. The pre-warning slice is one period before the logged warning,
not an instrumented entry timestamp or a measurement of the controller's TF buffer.
"""
import argparse
from bisect import bisect_right
from contextlib import closing
import json
from pathlib import Path
import sys
import re
import sqlite3
from struct import unpack_from

import yaml


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
RUNS = REPO / 'local-runs'
NS = 1_000_000_000
WARNING = re.compile(r'\[(\d+)\.(\d+)\] \[(tb[123])\.controller_server\]: Control loop missed its desired rate of ([\d.]+)Hz')


def warning_times(case):
    text = (case/'launch.log').read_text(errors='replace')
    warnings = WARNING.findall(text)
    if len(warnings) != text.count('.controller_server]: Control loop missed its desired rate'):
        raise ValueError(f'{case}: unrecognized control warning')
    if not warnings:
        return []
    # Bind wall timestamps to the observed physical clock, including pauses.
    with (case/'source-observer-takes.jsonl').open() as stream:
        stamp = json.loads(next(stream))['after']
    offset = stamp['realtime_ns']-stamp['monotonic_ns']
    coordinator = json.loads((case.with_name(case.name+'.time-control')/'coordinator.json').read_bytes())
    ticks = [(r[1]+offset,r[3]) for r in coordinator['records'] if r[0]=='actual_clock']
    out = []
    for sec,frac,robot,hz in warnings:
        wall = int(sec)*NS+int(frac.ljust(9,'0'))
        index = bisect_right(ticks,wall,key=lambda p:p[0])-1
        if index < 0:
            raise ValueError(f'{case}: warning before the first observed clock')
        out.append((robot,ticks[index][1],round(NS/float(hz))))
    return out


def samples(case, robot, include_tf):
    """Read only standard little-endian CDR header prefixes of these fixed topics."""
    scan, correction, odom = [], [], []
    for path in (case/'bag').glob('*.db3'):
        with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True)) as db:
            for suffix in (('scan','tf') if include_tf else ('scan',)):
                topic = f'/{robot}/{suffix}'
                tid, = db.execute('select id from topics where name=?',(topic,)).fetchone()
                for t,body in db.execute('select timestamp,substr(data,1,48) from messages where topic_id=?',(tid,)):
                    if body[:4]!=b'\x00\x01\x00\x00':
                        raise ValueError(f'{case}: unsupported CDR header on {topic}')
                    if suffix=='scan':
                        target, start = scan, 4
                    elif body[20:24]==b'map\0' and body[28:33]==b'odom\0':
                        target, start = correction, 8
                    elif body[20:25]==b'odom\0' and body[32:47]==b'base_footprint\0':
                        target, start = odom, 8
                    else:
                        continue
                    sec,ns = unpack_from('<iI',body,start)
                    target.append((t,sec*NS+ns))
    return sorted(scan),sorted(correction),sorted(odom)


def inspect(task):
    folder = RUNS/task
    slot, = json.loads((folder/'plan.json').read_bytes())['slots']
    case = folder/slot['identity']
    proof = json.loads((folder/'post-exit'/case.name/'proof.json').read_bytes())
    if not proof['copy_complete'] or not proof['all_owners_writers_gone']:
        raise ValueError(f'{task}: unclosed run')
    warnings = warning_times(case)
    for robot in ('tb1','tb2','tb3'):
        events = [(g,period) for name,g,period in warnings if name==robot]
        scan,correction,odom = samples(case,robot,bool(events))
        gaps = [b[1]-a[1] for a,b in zip(scan,scan[1:])]
        params = yaml.safe_load((case/f'slam_{robot}.yaml').read_text())
        timeout = round(NS*params[f'/{robot}/slam_toolbox']['ros__parameters']['transform_timeout'])
        snapshots = []
        for g,period in events:
            at = g-period
            def index(rows):
                return bisect_right(rows,at,key=lambda p:p[0])-1
            i,j,k = index(scan),index(correction),index(odom)
            if min(i,j,k)<0:
                raise ValueError(f'{case}: missing {robot} data before G{g/NS}')
            s,m,o = scan[i][1],correction[j][1],odom[k][1]
            snapshots.append(dict(warning_g=g/NS,slice_g=at/NS,scan_stamp=s/NS,
                scan_gap_ms=gaps[i]/1e6 if i<len(gaps) else None,
                map_to_odom_stamp=m/NS,odom_to_base_stamp=o/NS,
                map_tf_matches_scan=(m==s+timeout),odom_ahead_ms=(o-m)/1e6))
        yield dict(task=task,case=case.name,robot=robot,scans=len(scan),
                   max_scan_gap_ms=max(gaps)/1e6,warnings=len(events),slices=snapshots)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task',nargs='+')
    for task in parser.parse_args().task:
        for row in inspect(task):
            print(json.dumps(row))
