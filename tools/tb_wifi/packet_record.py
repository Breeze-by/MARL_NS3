"""Extract a verified navigation request and its reply without rewriting PCAP bytes."""
import argparse
from collections import defaultdict
import csv
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess

from tools.tb_t98.protocol import HEADER
from . import evidence, pcap
from .bench_report import BASE, read, write


def read_log(path):
    if path.is_file():
        return read(path)
    with subprocess.Popen(['zstd','-qdc',str(path)+'.zst'],stdout=subprocess.PIPE) as proc:
        result = json.load(proc.stdout)
        if proc.wait():
            raise ValueError(f'Incomplete archived file: {path}')
        return result


def goal(body):
    """Humble little-endian CDR: goal UUID, PoseStamped, behavior tree."""
    if body[:4]!=b'\x00\x01\x00\x00':
        raise ValueError('Expected little-endian CDR')
    sec,ns,n = struct.unpack_from('<iII',body,20)
    frame = body[32:32+n-1].decode()
    offset = 4+((28+n+7)//8)*8
    pose = struct.unpack_from('<7d',body,offset)
    return dict(request_uuid=body[4:20].hex(),actual_goal_stamp=sec+ns/1e9,
                actual_goal_frame=frame,actual_goal_position=list(pose[:3]),
                actual_goal_quaternion=list(pose[3:]))


def selection(wifi,chain):
    """Include each TCP segment and MAC attempt covering the MR3 interval,
    plus the immediate MAC reply and cumulative TCP acknowledgment if seen.
    """
    picks = defaultdict(dict)
    for label,p in chain.items():
        src,dst = p['tx_node'],p['rx_node']
        for i in p['tx_records']:
            picks[src][i] = f'{label} data TX'
        for i in p['rx_records']:
            picks[dst][i] = f'{label} data RX'
        ack = p['mac_reply']
        if ack:
            picks[dst][ack['record']] = f"{label} {ack['kind']} TX"
            for row in pcap.packets(wifi/f'node{src}.pcap'):
                if (row['rx'] and row['kind']==ack['kind'] and row['mac_dst']==ack['mac_dst']
                        and 0<row['ns']-ack['ns']<100_000
                        and all(row.get(k)==ack.get(k) for k in ('mac_src','tid','start','bitmap'))):
                    picks[src][row['record']] = f"{label} {ack['kind']} RX"
                    break
        if p['tcp_ack']:
            r = p['tcp_ack']['record']
            picks[src][r] = picks[src].get(r,'')+f' {label} TCP ACK RX'
    return picks


def excerpt(wifi,out,picks):
    index = []
    for node,positions in picks.items():
        name = f'node{node}.pcap'
        with (wifi/name).open('rb') as src, (out/name).open('xb') as dst:
            dst.write(src.read(pcap.GLOBAL.size))
            number = 0
            for i in range(1,max(positions)+1):
                header = src.read(pcap.RECORD.size)
                sec,us,n,original = pcap.RECORD.unpack(header)
                if i not in positions:
                    src.seek(n,1)
                    continue
                packet = src.read(n)
                if len(packet)!=n or n!=original:
                    raise ValueError('Truncated sample')
                dst.write(header+packet)
                number += 1
                index.append(dict(file=name,sample_record=number,source_record=i,
                                  pcap_us=sec*1_000_000+us,role=positions[i].strip()))
    write(out/'index.csv',index)


def extract(case,out):
    task = case.parent
    comm = read(task/'comm-audit'/f'{case.name}.json')
    witness = comm['evidence']['air']['e2e']
    if comm['state']!='VERIFIED' or witness['status']!='verified_goal':
        raise ValueError('Expected an already verified SendGoal')
    wifi = case/'wifi'
    summary = read(wifi/'summary.json')
    request,reply = witness['frame']['id'],witness['reply_frame']
    packets = {HEADER.unpack_from(packet)[7]:packet for _,_,batch in pcap.replay(wifi/'replay.bin')
               for stamp,packet in batch if HEADER.unpack_from(packet)[7] in (request,reply)}
    dispatch = goal(packets[request][HEADER.size:])
    uid = dispatch['request_uuid']
    if uid!=witness['uuid'] or packets[reply][HEADER.size+4]!=1:
        raise ValueError('Request or acceptance disagrees with the stored witness')
    hq = {}
    with (case/'controller/allocation-events.jsonl').open() as log:
        for line,raw in enumerate(log,1):
            if uid in raw and raw.startswith('{"kind": "rl_actual_nav2_goal_'):
                event = json.loads(raw)
                hq[event['kind'].split('_')[-1]]=dict(event,line=line)
    if (not dispatch.items()<=hq['request'].items() or not hq['response']['accepted']
            or hq['response']['accepted_uuid']!=uid):
        raise ValueError('Humble CDR goal differs from controller record')
    ports = read(case/'robot-ports.json')['robots'][witness['robot']]
    calls = [r for r in ports['action_calls'] if r['uuid']==uid]
    events = [r for r in ports['motion']['events'] if r['uuid']==uid]
    with (wifi/'txrx.csv').open() as ledger:
        frames = {int(r['id']):{k:int(v) for k,v in r.items()} for r in csv.DictReader(ledger)
                  if int(r['id']) in packets}
    raws = read_log(case/'network-gateway.json')['records']
    records = [r for r in raws if r.get('rpc_id')==witness['rpc'] and
               r.get('flow',r.get('meta',{}).get('flow')) in (frames[request]['flow'],frames[reply]['flow'])]
    del raws
    chain = {}
    for name,i in (('request',request),('reply',reply)):
        digest = sha256(packets[i][HEADER.size:]).hexdigest()
        capture, = [r for r in records if r['kind']=='action_CDR_capture' and r['flow']==frames[i]['flow']]
        dest, = [r for r in records if r['kind']=='action_CDR_actual_destination' and r['meta']['native_id']==i]
        if not capture['cdr_sha256']==dest['cdr_sha256']==digest:
            raise ValueError(f'{name}: CDR mismatch')
        chain[name] = evidence.verify_packet(wifi,packets[i],frames[i],summary)
    result = dict(source=case.as_posix(),session=comm['session'],raw_ids=[request,reply],
                  rpc=witness['rpc'],decoded_request=dispatch,controller=hq,
                  gateway=records,robot_action_calls=calls,robot_motion=events,
                  txrx=frames,radio=chain,pcap_offset_ns=summary['offset_ns'],
                  scope='Raw PCAP timestamps include the 2s association period and are truncated '
                        'to microseconds. trace.csv line numbers and G nanoseconds refer to the original. '
                        'A-MPDU subframes can reach TCP before the full PPDU end notification.')
    out.mkdir(parents=True)
    excerpt(wifi,out,selection(wifi,chain))
    with (out/'chain.json').open('x') as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(uid,request,reply,out)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',type=Path)
    parser.add_argument('name',help='New folder under the validation directory')
    args = parser.parse_args()
    if Path(args.name).name!=args.name or args.name in ('','..'):
        parser.error('Expected a simple folder name')
    extract(args.case,BASE/args.name)
