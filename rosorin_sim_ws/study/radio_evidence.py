"""Check the isolated endpoint manifests and join every MR3 receipt to transmitted TCP bytes."""
from collections import Counter, defaultdict
import csv
import zlib

from .radio_flows import ROOT, OUT, read, write
from .radio import attempts
from tools.tb_t98.protocol import decode_header
from tools.tb_wifi import pcap


def endpoints(case, session):
    sources = {'central': {'hq.py','map_identity.py','transport_qos.py'}}
    for name in ('tb1','tb2','tb3'):
        sources[name] = {'relay.py','controller_server','planner_server','smoother_server',
            'lifecycle_manager','bt_navigator','velocity_smoother','behavior_server','waypoint_follower',
            'multirobot_slam_toolbox_node','robot_state_publisher','joint_state_publisher'}
    records = []
    for role, domain in zip(sources, (91,93,94,95)):
        files = sorted((case/'endpoints'/role).glob('endpoint-*.json'))
        nodes = [read(f) for f in files]
        if Counter(d['source'] or d['program'] for d in nodes) != Counter(sources[role]):
            raise ValueError(f'{case}: unexpected {role} business processes')
        config = f"{case.name}.{'business' if role=='central' else role}.json"
        for d in nodes:
            if (d['domain']!=domain or d['session']!=session or d['role']!=role or
                    d['domain_dirs']!=[str(domain)] or d['visible_configs']!=[config] or
                    d['simulation_files'] or not all(d[k] for k in
                        ('private_output','secure','shm_private','udp_only'))):
                raise ValueError(f'{case}: endpoint configuration mismatch')
        records.extend(nodes)
    for field in ('ipc','shm_device'):
        if len({r[field] for r in records}) != len(records):
            raise ValueError(f'{case}: shared endpoint {field}')
    return records


def packets(path):
    # Count every emitted record, including frames omitted by the TCP decoder.
    with path.open('rb') as stream:
        magic, major, minor, _, _, snap, link = pcap.GLOBAL.unpack(stream.read(pcap.GLOBAL.size))
        if (magic,major,minor,link)!=(0xa1b2c3d4,2,4,127):
            raise ValueError(f'{path}: expected radiotap')
        while header := stream.read(pcap.RECORD.size):
            _,_,length,size = pcap.RECORD.unpack(header)
            data = stream.read(length)
            if not len(data)==length==size<=snap:
                raise ValueError(f'{path}: incomplete PCAP')
            yield data


def air(folder, session):
    counts = Counter()
    with (folder/'air-types.csv').open() as stream:
        for row in csv.DictReader(stream):
            counts[int(row['node'])] += int(row['mpdu_attempts'])
    segments = defaultdict(list)
    tcp = Counter()
    for node in range(5):
        total = 0
        for frame in packets(folder/f'tx{node}.pcap'):
            total += 1
            data = pcap.decode(frame)
            if not data or data['kind']!='tcp':
                continue
            if data['rx'] or data['ip_src']!=f'10.22.0.{node+1}':
                raise ValueError('Unexpected packet origin')
            remote = int(data['ip_dst'].split('.')[-1])-1
            robot = max(node, remote)
            ports = (21000+robot,22000+robot)
            if (min(node,remote)!=0 or robot not in (1,2,3) or
                    (data['sport'],data['dport'])!=(ports[::-1] if node else ports)):
                raise ValueError('Unexpected TCP route')
            body = data['payload']
            direction = 'up' if node else 'down'
            if body:
                tcp[direction+'_data_attempts'] += 1
                # TCP can retransmit a shorter/longer range at the same sequence.
                # Compare all overlapping bytes while assembling below.
                segments[node,remote].append((data['tcp_seq'],body))
            else:
                tcp[direction+('_pure_ack' if data['flags']==16 else '_other_control')] += 1
        if total!=counts[node]:
            raise ValueError(f'{folder}: node {node}: {total} capture records vs {counts[node]} MPDU')
    streams = {}
    for key, pieces in segments.items():
        data = bytearray()
        for start, body in sorted(pieces):
            offset = start-1  # TCP SYN occupies sequence 0 in the study worker.
            overlap = min(len(data)-offset,len(body))
            if overlap<0 or data[offset:offset+overlap]!=body[:overlap]:
                raise ValueError(f'{folder}: gap or conflicting TCP bytes at {key} {start}')
            data.extend(body[overlap:])
        streams[key] = memoryview(data)
    used, matched = Counter(), Counter()
    with (folder/'txrx.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['channel']=='0':
                continue
            key = int(row['src']),int(row['dst'])
            size, offset = int(row['bytes']),int(row['tcp_seq'])-1
            packet = streams[key][offset:offset+size]
            meta, _ = decode_header(packet,session,int(row['channel']),bool(key[0]),int(row['seq']))
            if (offset!=used[key] or len(packet)!=size or meta['tcp_bytes']!=size or
                    any(meta[k]!=int(row[v]) for k,v in
                        [('native_id','id'),('flow','flow'),('sender','src'),('receiver','dst')])
                    or zlib.crc32(packet)!=int(row['crc32'])):
                raise ValueError(f"{folder}: no matching on-air frame {row['id']}")
            used[key] += size
            matched['up' if key[0] else 'down'] += 1
    if len(streams)!=6 or used!={k:len(v) for k,v in streams.items()}:
        raise ValueError(f'{folder}: unmatched business TCP stream')
    return dict(tx_records=sum(counts.values()), matched_up=matched['up'], matched_down=matched['down'],
                matched_bytes=sum(used.values()), **tcp)


def inspect(spec):
    task = ROOT/'local-runs'/spec['task']
    case = task/spec['case']
    session = int(spec['session'])
    comm = read(task/'comm-audit'/f'{case.name}.json')
    audit = read(task/'audit'/f'{case.name}.json')
    if not read(task/'post-exit'/f'{case.name}/proof.json').get('copy_complete') or not (case/'wifi/air-types.csv').exists():
        return dict(spec, status='no_verified_audit'), []
    records = endpoints(case,session)
    sent = air(case/'wifi',session)
    if not audit.get('gateway'):
        return dict(spec,status='air_only_no_gateway_audit',endpoints=len(records),**sent), records
    gw = audit['gateway']
    if (comm and comm['session']!=session or audit['session']!=session or
            gw['clock_hub_business_messages'] or gw['continuity']['graph_issues'] or
            not gw['graph_checks'] or not gw['robot_ports_checks'] or
            sent['matched_up']+sent['matched_down']!=gw['ns3_business_messages']):
        raise ValueError(f'{task}: wireless or domain evidence mismatch')
    errors = gw['continuity']['errors']
    status = 'matched' if comm.get('state')=='VERIFIED' and not errors else 'air_only_unqualified'
    return dict(spec,status=status,source_errors=' | '.join(errors),endpoints=len(records),graph_checks=gw['graph_checks'],
                robot_checks=gw['robot_ports_checks'],hub_business=gw['clock_hub_business_messages'],
                hq_callbacks=sum(gw['hq_callbacks'].values()),**sent),records


if __name__=='__main__':
    results, details = [], []
    for spec in attempts():
        report, records = inspect(spec)
        results.append(report)
        details.extend(dict(task=spec['task'],**record) for record in records)
        print(spec['task'],report['status'],report.get('matched_up'),report.get('matched_down'),flush=True)
    write(OUT/'isolation.csv',results)
    write(OUT/'endpoints.csv',details)
