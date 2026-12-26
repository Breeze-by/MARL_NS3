"""Read-only traffic budgets for the nine closed tbrf25 good Wi-Fi windows."""
from collections import Counter,defaultdict
import csv
from hashlib import sha256
import json
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import time

from tools.tb_compact.codec import encode,decode,FLOWS
from tools.tb_sync.inputs import read,ARRIVAL
from tools.tb_t98.protocol import HEADER,MAGIC,VERSION
from tools.tb_wifi.pcap import replay
from .paired import write


OUT = Path('results/tb-traffic')
NS = 10**9
WHEELS = {'wheel_left_link','wheel_right_link'}
TF_CAPTURE = re.compile(
    rb'\{"flow": (23|43|63), "robot": (\d+), "bytes": (\d+), [^{}]*?"tf_edges": (\[[^\]]*\]), '
    rb'"source_send_returned": true, "direct_native_id": (\d+), "capture_seq": \d+, "source_topic": "/tb(\d)/tf"')


def windows():
    with (OUT/'windows.csv').open() as source:
        for row in csv.DictReader(source):
            if row['arm']=='good' and row['task'].startswith('tbrf25'):
                yield row,Path('local-runs')/row['task']/row['case']


def budget(row,case):
    """Per robot, keep the first feedback and require 100 sim ms between kept admissions."""
    end = round(float(row['end_g'])*NS)
    totals = [Counter() for _ in range(4)]
    tf,feedback = {},[]
    with (case/'wifi/txrx.csv').open() as stream:
        for r in csv.DictReader(stream):
            t,n = int(r['capture_ns']),int(r['channel'])
            if n==0 or not 20*NS<=t<end:
                continue
            flow,i,size = int(r['flow']),int(r['id']),int(r['bytes'])
            totals[n].update(frames=1,mr3_bytes=size)
            if flow==20*n+3:
                tf[i]=(n,size)
            elif flow==20*n+206:
                feedback.append((i,t,n,size))
    last = [0]*4
    for i,t,n,size in sorted(feedback):
        totals[n].update(feedback_frames=1,feedback_bytes=size)
        if t>=last[n]+NS//10:
            last[n]=t
            totals[n].update(feedback_kept=1)
        else:
            totals[n].update(feedback_saved_frames=1,feedback_saved_bytes=size)
    gateway = read(case/'network-gateway.json')
    start = gateway.index(b'"R": {"captured":',gateway.index(b'"topics": {"C":'))
    for m in TF_CAPTURE.finditer(gateway,start):
        flow,robot,payload,edges,ident,topic = m.groups()
        ident = int(ident)
        if ident not in tf:
            continue
        n,size = tf.pop(ident)
        if int(flow)!=20*n+3 or int(robot)!=n or int(topic)!=n or int(payload)+HEADER.size!=size:
            raise ValueError(f'{case} inconsistent TF frame {ident}')
        edges = json.loads(edges)
        children = [e['child_frame_id'] for e in edges if e['frame_id']=='base_link' and e['child_frame_id'] in WHEELS]
        kind = 'nonwheel' if not children else 'wheel_only' if len(edges)==len(children) else 'mixed'
        totals[n].update(tf_frames=1,tf_bytes=size,left_edges=children.count('wheel_left_link'),
                         right_edges=children.count('wheel_right_link'),
                         **{kind+'_frames':1,kind+'_bytes':size})
    totals[0] = sum(totals[1:],Counter())
    if tf or totals[0]['frames']!=int(row['frames']) or totals[0]['mr3_bytes']!=int(row['mr3_bytes']):
        raise ValueError(f'{case}: unmatched TF IDs or inconsistent business denominator')
    for n,c in enumerate(totals):
        combined = c['wheel_only_frames']+c['feedback_saved_frames']
        saved = c['wheel_only_bytes']+c['feedback_saved_bytes']
        fields = ('frames','mr3_bytes','tf_frames','tf_bytes','left_edges','right_edges',
                  'wheel_only_frames','wheel_only_bytes','mixed_frames','mixed_bytes',
                  'nonwheel_frames','nonwheel_bytes','feedback_frames','feedback_bytes',
                  'feedback_kept','feedback_saved_frames','feedback_saved_bytes')
        yield dict(task=row['task'],block=row['block'],robot=f'tb{n}' if n else 'all',
                   window_s=row['window_s'],**{k:c[k] for k in fields},
                   wheel_only_hz=c['wheel_only_frames']/float(row['window_s']),
                   feedback_hz=c['feedback_frames']/float(row['window_s']),
                   combined_saved_frames=combined,combined_saved_bytes=saved,
                   saved_frame_fraction=combined/c['frames'],saved_byte_fraction=saved/c['mr3_bytes'])


def budgets():
    records = [r for row,case in windows() for r in budget(row,case)]
    write(OUT/'codec-budget.csv',records)


KINDS = {1:'map',5:'costmap',10:'mask',13:'shared'}


def bindings(case,end):
    """Join the capture, TCP return and original destination on native ID."""
    frames = {}
    pattern = rb'\{"sequence": \d+, "sender": \d, "receiver": \d, "flow": (?:'+b'|'.join(
        str(f).encode() for f in sorted(FLOWS))+rb'), [^{}]+\}'
    for m in re.finditer(pattern,read(case/'ros-delay-queue.json')):
        rec = json.loads(m.group())
        if 20*NS<=rec['wifi_admit_ns']<end:
            frames[rec['sequence']]=rec
    for raw,rpc in ARRIVAL.findall(read(case/'network-gateway.json')):
        if not re.search(rb'"flow": (?:[246][15]|[357][03]),',raw):
            continue
        info = json.loads(raw)
        i = info['native_id']
        if i in frames:
            rec = frames[i]
            if (rec['flow']!=info['flow'] or rec['rx_mr3_sha256']!=rec['tx_mr3_sha256']
                    or rec['wifi_rx_ns']!=info['wifi_rx_ns'] or int(rpc)!=0):
                raise ValueError(f'Inconsistent wireless evidence at {case} #{i}')
            rec['meta']=info
    return frames


def sources(case,dbfiles):
    """Use the same ROS grid types and production merger. Read only subscribed topics."""
    import sqlite3
    from contextlib import closing
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import deserialize_message,serialize_message
    from shared_navigation_map import robot_navigation_map,ROBOTS
    from tools.tb_t98.map_identity import grid_identity
    from workspace.src.merge_map.merge_map.merge_map import merge_maps

    own = {}
    grids = defaultdict(list)
    topics = {f'/{r}/{topic}':20*i+k for i,r in enumerate(ROBOTS,1)
              for k,topic in ((1,'map'),(5,'local_costmap/costmap'))}
    for path in dbfiles:
        with closing(sqlite3.connect(f'file:{path}?mode=ro&immutable=1',uri=True)) as db:
            for topic,raw in db.execute("SELECT name,data FROM topics JOIN messages ON topics.id=topic_id "
                    "WHERE type='nav_msgs/msg/OccupancyGrid' AND name IN (?,?,?,?,?,?)",tuple(topics)):
                flow = topics[topic]
                t,ns = struct.unpack_from('<iI',raw,4)
                stamp = t*NS+ns
                grids[flow,stamp].append(raw)
                if flow%20==1:
                    own[topic.split('/')[1],stamp] = deserialize_message(raw,OccupancyGrid)
    poses = json.loads((case.parent/'ready'/f'{case.name}.json').read_bytes())['common_start_xy_yaw']
    with (case/'shared-navigation-map-publication.jsonl').open() as f:
        for r in map(json.loads,f):
            if r.get('phase')!='shared_navigation':
                continue
            i = ROBOTS.index(r['topic'].split('/')[1])
            inputs = [own.get((name,round(r['source_stamps'][name]*NS))) for name in ROBOTS]
            if any(g is None for g in inputs):
                continue
            grid = robot_navigation_map(inputs,poses,i,merge_maps)
            grid.info.map_load_time.sec,grid.info.map_load_time.nanosec = divmod(r['map_load_sim_ns'],NS)
            if grid_identity(grid)==r['grid_identity']:
                grids[(i+1)*20+13,round(r['map_stamp']*NS)].append(bytes(serialize_message(grid)))
    return grids


def replay_fields(case):
    # DDS alignment octets can differ even for two typed copies of one
    # grid. Reuse observed octets or uniform fill, never credit a candidate
    # unless both the exact body and the complete MR3 identity match.
    padding = {k:dict.fromkeys([bytes(n),bytes([255])*n]) for k,n in ((1,4),(5,3),(10,3),(13,4))}
    templates,packets = {},{}
    for _,_,batch in replay(case/'wifi/replay.bin'):
        for _,packet in batch:
            hdr = HEADER.unpack_from(packet)
            if hdr[6] not in FLOWS:
                continue
            packets[hdr[7]] = packet
            raw = packet[HEADER.size:]
            kind=hdr[6]%20
            if kind==10:
                raw = raw[4+int.from_bytes(raw[:4],'big'):]
                templates[hdr[6]]=raw[:104]
            if kind in (5,10):
                padding[kind][raw[21:24]]=None
            else:
                padding[1][raw[40:44]]=padding[13][raw[40:44]]=None
    return packets,templates,padding


def mask(meta,state,template,pads):
    from peer_geometry import physical_peer_mask
    from peer_keepout import mask_poses

    robot,h = meta['robot'],meta['original_header']
    origin = state['origins'][robot]
    if (h['frame_id']!='odom' or tuple(origin)!=struct.unpack_from('<dd',template,44)
            or state['nav2_peer_geometry']['nav2_lethal_radius_m']!=.30):
        raise ValueError('Unexpected mask lattice')
    raw = (physical_peer_mask(robot,mask_poses(robot,state),origin).tobytes() if state['ready']
           else bytes([100])*160000)
    lead = template[:4]+struct.pack('<iI',h['stamp_sec'],h['stamp_nanosec'])+template[12:21]
    for pad in dict.fromkeys([template[21:24],*pads]):
        body = lead+pad+template[24:]+raw
        if sha256(body).hexdigest()==meta['mask_cdr_sha256']:
            binding = json.dumps(meta,separators=(',',':')).encode()
            return struct.pack('!I',len(binding))+binding+body


def payloads(case,frames,dbfiles):
    grids = sources(case,dbfiles)
    packets,templates,padding = replay_fields(case)
    states = {r['sequence']:r for r in map(json.loads,(case/'peer-keepout.jsonl').open())}
    masks = {}
    for rec in map(json.loads,(case/'bound-mask-publications.jsonl').open()):
        h = rec['original_header']
        masks[int(rec['robot'][2])*20+10,h['stamp_sec']*NS+h['stamp_nanosec']]=rec
    for q in frames:
        h = q['meta']
        i,flow,stamp = h['native_id'],h['flow'],h['source_stamp_ns']
        k = flow%20
        size = h['tcp_bytes']-HEADER.size
        head = HEADER.pack(MAGIC,VERSION,h['tcp_channel'],h['sender'],h['receiver'],h['session_id'],
            flow,i,h['tcp_sequence'],0,h['endpoint_capture_monotonic_ns'],stamp,size)
        body = None
        if i in packets:
            body = packets[i][HEADER.size:]
        elif k==10:
            record = masks[flow,stamp]
            body = mask(record,states[record['bound_state']['sequence']],templates[flow],padding[k])
        else:
            for raw in grids.get((flow,stamp),[]):
                if len(raw)!=size:
                    continue
                start,end = (21,24) if k==5 else (40,44)
                for pad in dict.fromkeys([raw[start:end],*padding[k]]):
                    candidate = raw[:start]+pad+raw[end:]
                    if sha256(candidate).hexdigest()==q['rx_cdr_sha256']:
                        body = candidate
                        break
                if body is not None:
                    break
        packet = None
        if body is not None:
            packet = head+body
            if (sha256(body).hexdigest()!=q['rx_cdr_sha256'] or
                    sha256(packet).hexdigest()!=q['tx_mr3_sha256']):
                raise ValueError(f"Unverified body or full MR3 identity #{i}")
        yield q,packet,i in packets


def bench(case,records,*dbfiles):
    frames = json.loads(records.read_bytes())
    counters = defaultdict(Counter)
    prev_body,prev_cells = {},{}
    for q,p,recorded in payloads(case,frames,dbfiles):
        f = q['flow']
        c = counters[KINDS[f%20]]
        digest = q['rx_cdr_sha256']
        c.update(frames=1,mr3_bytes=q['tcp_bytes'],adjacent_same_payload=prev_body.get(f)==digest)
        prev_body[f]=digest
        if p is None:
            prev_cells.pop(f,None)
            continue
        before = time.thread_time_ns()
        compressed = encode(p)
        middle = time.thread_time_ns()
        restored = decode(compressed)
        after = time.thread_time_ns()
        if restored!=p:
            raise ValueError('Full MR3 round trip failed')
        offset = HEADER.size
        if f%20==10:
            offset += 4+int.from_bytes(p[offset:offset+4],'big')
        cells=p[offset+104:]
        if len(cells)!=struct.unpack_from('<I',p,offset+100)[0]:
            raise ValueError('Grid extents differ')
        c.update(matched=1,replay_frames=recorded,matched_bytes=len(p),wire_bytes=len(compressed),
                 compressed=len(compressed)<len(p),roundtrips=1,encode_cpu_ns=middle-before,
                 decode_cpu_ns=after-middle,adjacent_checked=f in prev_cells,
                 adjacent_same_cells=prev_cells.get(f)==cells)
        prev_cells[f]=cells
    print(json.dumps(counters))


def measure():
    work = Path('local-runs/tbvol25')
    work.mkdir(exist_ok=True)
    details,totals = [],[]
    for row,case in windows():
        with tempfile.TemporaryDirectory(dir=work) as tmp:
            records = Path(tmp)/'records.json'
            q = bindings(case,round(float(row['end_g'])*NS))
            records.write_text(json.dumps(list(q.values())))
            dbfiles = []
            for path in sorted((case/'bag').glob('bag_*.db3*')):
                if path.suffix=='.zst':
                    db = Path(tmp)/path.stem
                    with db.open('wb') as stream:
                        subprocess.run(['zstd','-qdc',path],stdout=stream,check=True)
                    dbfiles.append(db)
                elif path.suffix=='.db3':
                    dbfiles.append(path)
            stats = json.loads(subprocess.check_output(['bash','net01/ros-python.sh','-m',__spec__.name,
                                                        'bench',case,records,*dbfiles]))
        total = Counter()
        for kind,c in stats.items():
            total.update(c)
            details.append(dict(task=row['task'],block=row['block'],kind=kind,**c,
                                saved_bytes=c['matched_bytes']-c['wire_bytes']))
        saved = total['matched_bytes']-total['wire_bytes']
        original = int(row['mr3_bytes'])
        totals.append(dict(task=row['task'],block=row['block'],window_s=row['window_s'],
            business_bytes=original,**total,saved_bytes=saved,lower_bound_fraction=saved/original,
            conservative_mbps=(original-saved)*8/float(row['window_s'])/1e6))
        print(row['task'],[(k,c['matched'],c['frames']) for k,c in stats.items()],flush=True)
    write(OUT/'codec-flows.csv',details)
    write(OUT/'codec-windows.csv',totals)


if __name__=='__main__':
    if sys.argv[1:2]==['bench']:
        bench(*map(Path,sys.argv[2:]))
    elif sys.argv[1:]==['measure']:
        measure()
    else:
        budgets()
