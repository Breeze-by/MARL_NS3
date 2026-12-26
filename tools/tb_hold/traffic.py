"""Offline MR3 application load on eligible single-AP hold windows.

txrx.capture_ns is the native ns-3 admission time. Count every admitted
frame in [G20, autonomous end), including later TCP completions. The MR3
payload includes the bound-mask envelope. Exclude TCP/IP and radio overhead.
"""
import csv
from collections import Counter
from pathlib import Path

from tools.tb_t98.protocol import HEADER, ROUTES, channel_for
from tools.tb_wifi.design import VALID
from .paired import read, write


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT/'results/tb-wifi-motion/single/attempts.csv'
OUTPUT = ROOT/'results/tb-traffic'
TOPICS = {1:'map',2:'odom',3:'tf',4:'tf_static',5:'local_costmap/costmap',
          10:'bound_mask',11:'peer_keepout_state',12:'peer_keepout_filter_info',
          13:'shared_navigation/link_map',14:'plan'}
ACTION = ('send_goal_request','send_goal_response','get_result_request','get_result_response',
          'cancel_goal_request','cancel_goal_response','feedback','status','readiness')
MIRRORS = {89:'merge_map_copy',95:'controller_records'}


def route(flow):
    if flow in MIRRORS:
        return dict(robot='',scope='supervision',direction='loopback',purpose=MIRRORS[flow])
    sender,_ = ROUTES[flow]
    purpose = ACTION[flow%20] if flow>=200 else TOPICS[flow%20]
    return dict(robot='tb'+str(channel_for(flow)),scope='business',
                direction='uplink' if sender else 'downlink',purpose=purpose)


def stats(counts,seconds):
    frames,size = counts['frames'],counts['mr3_bytes']
    return dict(frames=frames,mr3_bytes=size,payload_bytes=size-frames*HEADER.size,
                hz=frames/seconds,mbps=size*8e-6/seconds,cross_end=counts['cross_end'])


def measure(attempt):
    task = ROOT/'local-runs'/attempt['task']
    case = task/attempt['case']
    proof = read(task/'comm-audit'/f'{case.name}.json')
    if (proof['state']!='VERIFIED' or proof['session']!=int(attempt['session'])
            or proof['case']!=case.name or proof['tb_wifi']['mode']!=attempt['arm']):
        raise ValueError(f'{case}: mismatched Wi-Fi audit')
    end = round(float(attempt['end_g'])*1e9)
    seconds = (end-20_000_000_000)/1e9
    info = {k:attempt[k] for k in ('task','case','block','arm','outcome','retest_of')}
    info.update(start_g=20,end_g=end/1e9,window_s=seconds)
    counters = {flow:Counter() for flow in ROUTES}
    with (case/'wifi/txrx.csv').open() as stream:
        for frame in csv.DictReader(stream):
            if not 20_000_000_000<=int(frame['capture_ns'])<end:
                continue
            flow = int(frame['flow'])
            counts = counters[flow]
            counts['frames'] += 1
            counts['mr3_bytes'] += int(frame['bytes'])
            counts['cross_end'] += int(frame['rx_ns'])>=end
    directions = {k:Counter() for k in ('uplink','downlink','loopback')}
    flows = []
    for flow,counts in sorted(counters.items()):
        metadata = route(flow)
        directions[metadata['direction']].update(counts)
        flows.append(dict(info,flow=flow,**metadata,**stats(counts,seconds)))
    business = directions['uplink']+directions['downlink']
    evidence = proof['evidence']
    if (business['frames']!=evidence['admitted_in_window']
            or business['frames']-business['cross_end']!=evidence['admit_to_tcp_s']['n']):
        raise ValueError(f'{case}: admission or TCP receipt count differs from audit')
    window = dict(info,**stats(business,seconds))
    for direction,counts in directions.items():
        prefix = 'supervision' if direction=='loopback' else direction
        window.update({prefix+'_'+k:v for k,v in stats(counts,seconds).items()})
    return window,flows


def main():
    windows,flows = [],[]
    with SOURCE.open() as stream:
        for attempt in csv.DictReader(stream):
            if attempt['outcome'] in VALID:
                window,records = measure(attempt)
                windows.append(window)
                flows.extend(records)
    OUTPUT.mkdir(exist_ok=True)
    write(OUTPUT/'flows.csv',flows)
    write(OUTPUT/'windows.csv',windows)
    print(len(windows),'windows',sum(w['frames'] for w in windows),'business frames',
          sum(w['mr3_bytes'] for w in windows),'MR3 bytes')


if __name__=='__main__':
    main()
