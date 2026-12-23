"""Read-only verification of the compact tbwproof22 sample. No ROS or simulator."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0,str(HERE.parents[2]))
from tools.tb_t98.protocol import HEADER, decode_header
from tools.tb_wifi import pcap
from tools.tb_wifi.packet_record import goal


def require(ok,message):
    if not ok:
        raise ValueError(message)


def capture(node,index):
    name = f'node{node}.pcap'
    rows = [r for r in index if r['file']==name]
    data = {}
    for r,p in zip(rows,pcap.packets(HERE/name),strict=True):
        number = int(r['source_record'])
        require(int(r['sample_record'])==p['record'] and int(r['pcap_us'])*1000==p['ns']
                and number not in data, f'{name} index mismatch at {number}')
        data[number] = p
    return data


def exchange(sender,receiver,tx,rx,ack,ack_rx,trace,lines):
    """Match two attempts, one reception and both sides of the 802.11 ACK."""
    a,b = (sender[i] for i in tx)
    c = receiver[rx]
    keys = ('mac_src','mac_dst','mac_seq','ip_src','ip_dst','ip_id','sport','dport',
            'tcp_seq','tcp_ack','payload')
    require(not a['rx'] and not b['rx'] and c['rx'] and
            (a['retry'],b['retry'],c['retry'])==(0,1,1) and
            all(a[k]==b[k]==c[k] for k in keys),'MAC retry or payload differs')
    for p,line,kind in zip((a,b,c),lines[:3],('PhyTxPsduBegin','PhyTxPsduBegin','MonitorSnifferRx')):
        r = trace[line]
        require(r['event']==kind and int(r['ns'])//1000==p['ns']//1000
                and int(r['tcp_bytes'])==len(p['payload']) and
                all(r[k]==str(p[k]) for k in keys[:-1]+('retry',)),f'Air mismatch at line {line}')
    sent_ack = pcap.mac_ack(list(receiver.values()),c)
    returned = sender[ack_rx]
    require(sent_ack==receiver[ack] and returned['kind']=='ack' and returned['rx']
            and returned['mac_dst']==c['mac_src'] and sent_ack['ns']<returned['ns']
            and int(trace[lines[3]]['ns'])//1000==sent_ack['ns']//1000
            and int(trace[lines[4]]['ns'])//1000==returned['ns']//1000,'MAC ACK mismatch')
    return c


def main():
    with (HERE/'index.csv').open() as stream:
        index = list(csv.DictReader(stream))
    with (HERE/'trace.csv').open() as stream:
        trace = {int(r['source_line']):r for r in csv.DictReader(stream)}
    chain = json.loads((HERE/'chain.json').read_bytes())
    require(all(int(r['ns'])-int(r['g_ns'])==2_000_000_000 for r in trace.values()),'Clock mismatch')
    ap,sta = capture(0,index),capture(1,index)
    request = exchange(ap,sta,[1462,1463],558,559,1464,trace,[19281,19326,19335,19340,19349])
    response = exchange(sta,ap,[567,568],1492,1493,569,trace,[19724,19781,19790,19801,19810])
    drop,other = trace[19296],trace[19291]
    start = int(other['g_ns'])
    require(drop['event']=='PhyRxDrop' and drop['detail']=='4' and other['event']=='PhyStateTx'
            and drop['node']==other['node']=='1' and drop['uid']==trace[19281]['uid']
            and start<=int(drop['g_ns'])<start+int(other['duration_ns'])
            and start//1000+2_000_000==sta[556]['ns']//1000==sta[557]['ns']//1000
            and trace[19316]['event']=='BackoffTrace' and trace[19316]['detail']=='2',
            'Missing TXING overlap or retry draw')
    require(response['tcp_ack']==request['tcp_seq']+len(request['payload'])
            and sta[573]['tcp_ack']==response['tcp_seq']+len(response['payload'])
            and all(r['flags']&16 for r in (response,sta[573])),'Cumulative TCP ACK mismatch')

    decoded = {}
    for packet in (request,response):
        data = packet['payload']
        offset = 0
        while offset<len(data):
            header = data[offset:offset+HEADER.size]
            ident = HEADER.unpack(header)[7]
            ledger = chain['txrx'][str(ident)]
            meta,rpc = decode_header(header,chain['session'],1,packet is response,ledger['seq'])
            size = meta['tcp_bytes']
            raw = data[offset:offset+size]
            require(ident not in decoded and len(raw)==size==ledger['bytes']
                    and meta['flow']==ledger['flow'] and packet['tcp_seq']+offset==ledger['tcp_seq'],
                    f'MR3 extent or sequence mismatch at {ident}')
            if str(ident) in chain['queue']:
                q = chain['queue'][str(ident)]
                require(sha256(raw).hexdigest()==q['tx_mr3_sha256']==q['rx_mr3_sha256']
                        and rpc==q['rpc_id'],f'MR3 content mismatch at {ident}')
            decoded[ident] = rpc,raw[HEADER.size:]
            offset += size
    rpc,body = decoded[22561]
    fields = goal(body)
    uid = fields['request_uuid']
    hq = chain['controller']
    require(fields.items()<=hq['request'].items() and fields==chain['decoded_request']
            and all(decoded[i][1][4:20].hex()==uid for i in (22576,22582)),
            'Goal UUID, position or feedback mismatch')
    require(rpc==decoded[22570][0]==chain['rpc'] and decoded[22570][1][4]==1
            and hq['response']['accepted_uuid']==uid and hq['response']['accepted']
            and any(e['kind']=='accepted' and e['uuid']==uid for e in chain['robot_motion'])
            and any(c['uuid']==uid and c.get('accepted') for c in chain['robot_action_calls']),
            'Nav2 or HQ acceptance mismatch')
    print(f"PASS  UUID {uid}  RPC {rpc}")
    print(f"MR3 22561  {len(request['payload'])} B  MAC seq {request['mac_seq']}  TXING → retry → ACK")
    print(f"TCP ACK {response['tcp_ack']}  MR3 22570 accepted  feedback 22576, 22582")


if __name__=='__main__':
    main()
