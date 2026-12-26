"""Join complete MR3 returns, published ROS data and native TCP receipts."""
from collections import Counter
import csv
from itertools import groupby
import json
from operator import itemgetter
from pathlib import Path

from tools.tb_comm import limits, wire
from tools.tb_stable.native import mapping
from .radio import BACKEND, LINKS, ROOT, TICK, online_artifacts, online_profile


START = 20_000_000_000


def read(path):
    return json.loads(path.read_bytes())


def install(mode,seed,*,separate_flows=()):
    from tools.tb_t98 import gateway_audit as audit

    check_tcp = audit.check_tcp
    def connections(gateway):
        check_tcp(gateway)
        connected, = audit.records(gateway,'tb_t98_tcp_connected')
        entry, = audit.records(gateway,'tb_wifi_profile')
        if (connected['links']!=LINKS or entry['profile']!=online_profile(mode,seed,entry['profile']['session'])
                or entry['worker_pid']<=0):
            raise ValueError('Missing ns-3 TCP endpoints or incorrect Wi-Fi profile')

    # Verify the real dispatch order first. Join by global ID for the original
    # capture, payload and RPC checks without changing the consumer trace.
    audit.check_tcp = connections
    joined = limits.with_limits(audit.check_fifo,[
        ("'ROS_LOCAL_WALL_DELAY_FIFO'",repr(BACKEND)),
        ("records(gateway, 'destination_complete_message')",
         "sorted(records(gateway, 'destination_complete_message'), key=lambda e:e['meta']['native_id'])"),
        ("arrivals = records(gateway, 'action_CDR_actual_destination')",
         "arrivals = sorted(records(gateway, 'action_CDR_actual_destination'),key=lambda e:e['meta']['native_id'])"),
        # Cross-frame timestamps are checked in dispatch order below.
        ("or previous_release > frame['tcp_sent_monotonic_ns']", ""),
        ("or previous_arrival > meta['endpoint_receive_monotonic_ns']", ""),
        ("'tcp_sent_monotonic_ns'","'wifi_submit_monotonic_ns'"),
        ("'tcp_received_monotonic_ns'","'wifi_return_monotonic_ns'"),
        ('Invalid D0 frame','Invalid Wi-Fi frame')])
    def check_fifo(gateway,queue,session):
        ids = check_dispatch(queue['frames'],audit.records(gateway,'destination_complete_message'),separate_flows)
        actions = [r['meta']['native_id'] for r in audit.records(gateway,'action_CDR_actual_destination')]
        if ids!=actions:
            raise ValueError('Action destination order differs from dispatch')
        return joined(gateway,queue,session)
    audit.check_fifo = check_fifo
    topics,masks = audit.check_topics,audit.check_masks
    def in_capture_order(rows,frames,key):
        last = Counter()
        for row in rows:
            i = key(row)
            channel = dispatch_key(frames[i-1],separate_flows)
            if i<=last[channel]:
                raise ValueError(f'Reordered Wi-Fi publication on channel {channel}')
            last[channel] = i
        return sorted(rows,key=key)

    def check_topics(gateway,queue,case,with_identity=False):
        aligned = {side:dict(table,delivered=in_capture_order(table['delivered'],queue['frames'],itemgetter('native_id')))
                   for side,table in gateway['topics'].items()}
        return topics(dict(gateway,topics=aligned),queue,case,with_identity)

    def check_masks(case,gateway,queue,session,ports,continuity):
        aligned = in_capture_order(gateway['bound_masks'],queue['frames'],lambda r:r['native']['native_id'])
        return masks(case,dict(gateway,bound_masks=aligned),queue,session,ports,continuity)

    audit.check_topics = check_topics
    audit.check_masks = check_masks
    audit.check_gateway = limits.with_limits(audit.check_gateway,[
        ("'ROS_LOCAL_WALL_DELAY_FIFO'",repr(BACKEND)),
        ('ns3_business_messages=0,',"""clock_hub_business_messages=0,
        ns3_business_messages=sum(v for k,v in counts.items() if k not in SUPERVISION),
        wifi=ready['tb_wifi'],worker_pid=next(records(gateway,'tb_wifi_profile'))['worker_pid'],""")])


def dispatch_key(frame,separate_flows):
    flow = frame['flow']
    separate = flow in separate_flows and frame['capture_sim_ns']>=START
    return (frame['tcp_channel'],flow if separate else None)


def check_dispatch(frames,events,separate_flows=()):
    last_id = Counter()
    actions = []
    release = sim = arrival = 0
    for event in events:
        meta = event['meta']
        i,channel = meta['native_id'],meta['tcp_channel']
        if not 1<=i<=len(frames):
            raise ValueError(f'Invalid Wi-Fi dispatch ID {i}')
        frame = frames[i-1]
        key = dispatch_key(frame,separate_flows)
        if i<=last_id[key]:
            raise ValueError(f'Out-of-order Wi-Fi dispatch on channel {channel}')
        if (frame['tcp_channel']!=channel or frame['release_monotonic_ns']<release
                or frame['release_sim_ns']<sim or meta['endpoint_receive_monotonic_ns']<arrival):
            raise ValueError(f'Inconsistent Wi-Fi dispatch timestamps at {i}')
        if frame['flow']>=200:
            actions.append(i)
        last_id[key] = i
        release,sim,arrival = frame['release_monotonic_ns'],frame['release_sim_ns'],event['monotonic_ns']
    return actions


def check_worker(directory, config, pid):
    boot = read(directory/'worker.json')
    exit_row = read(directory/'exit.json')
    native = read(directory/'summary.json')
    files = online_artifacts()
    exe = Path('/mnt')/files[0].relative_to(ROOT)
    output = Path('/mnt')/directory.relative_to(ROOT)
    command = [str(exe),config['mode'],str(config['seed']),str(config['session']),str(output)]
    if (boot['config']!=config or boot['argv']!=command or boot['pid']!=pid or exit_row['pid']!=pid
            or not exit_row['clean'] or exit_row['returncode']!=0
            or any(exit_row[k] for k in ('unsent','in_flight','buffered','waiting'))
            or not native['clean'] or native['final_ns']!=exit_row['last_step_ns']
            or any(native[k]!=config[k] for k in ('mode','seed','session','mcs','power_dbm',
                                                  'load_mbps','loss_db','offset_ns'))
            or bool(native['udp_sent'])!=bool(config['load_mbps'])):
        raise ValueError('Unverified ns-3 worker or incomplete shutdown')
    for path,entry in zip(files,boot['loaded'],strict=True):
        mapping([entry],path)
    return native


def check_admissions(directory,frames,native):
    """Reconstruct admission independently from observed R92 jumps. A skipped
    tick supplies no extra anchor. Only the frozen close can lack a right edge.
    """
    with (directory/'anchors.csv').open() as stream:
        anchors = [(int(r['sim_ns']),int(r['monotonic_ns'])) for r in csv.DictReader(stream)]
    if not anchors or any(g>=h or a>=b for (g,a),(h,b) in zip(anchors,anchors[1:])):
        raise ValueError('Missing or unordered R92 clock anchors')
    bounds = {g:(a,h,b) for (g,a),(h,b) in zip(anchors,anchors[1:])}
    g,a = anchors[-1]
    bounds[g] = (a,None,None)
    with (directory/'mobility.csv').open() as stream:
        steps = list(csv.DictReader(stream))
    if (not steps or int(steps[-1]['model_updates'])==0
            or sum(int(r['frames']) for r in steps)!=len(frames)):
        raise ValueError('Missing robot mobility or ns-3 admissions')
    fields = ('capture_sim_ns','capture_monotonic_ns','wifi_admit_ns','wifi_submit_step_ns',
              'wifi_submit_monotonic_ns','wifi_return_monotonic_ns','wifi_rx_ns','wifi_step_ns',
              'release_sim_ns','release_monotonic_ns')
    stats = dict(anchors=len(anchors),interval_frames=0,drain_frames=0,
                 clipped_right=0,skipped_tick_frames=0,aligned_ties=0)
    previous = index = 0
    drain_at = -1
    preceding = {}
    for batch in steps:
        target,n,closing = (int(batch[k]) for k in ('step_ns','frames','drain'))
        if (not previous<target<=previous+1_000_000_000 or n<0 or closing not in (0,1)
                or drain_at>=0 and not closing):
            raise ValueError('Invalid ns-3 step or drain transition')
        if closing and drain_at<0:
            drain_at = previous
        preceding[target] = previous
        for f in frames[index:index+n]:
            index += 1
            if any(type(f.get(k)) is not int for k in fields):
                raise ValueError(f'Missing timing field at frame {index}')
            g,wall = f['capture_sim_ns'],f['capture_monotonic_ns']
            submit,admit = f['wifi_submit_monotonic_ns'],f['wifi_admit_ns']
            if (g not in bounds or f['sequence']!=index or f['wifi_submit_step_ns']!=target
                    or f.get('wifi_submit_drain') is not bool(closing)
                    or not previous<=admit<=target<=f['wifi_step_ns']
                    or not wall<=submit<=f['wifi_return_monotonic_ns']<=f['release_monotonic_ns']):
                raise ValueError(f'Inconsistent ns-3 batch or clock at frame {index}')
            left,right_g,right = bounds[g]
            if wall<left or right is not None and wall>right:
                raise ValueError(f'Capture outside R92 clock interval at frame {index}')
            if closing and (previous>g or right is None or right>submit):
                kind,expected = 'drain',max(g,previous)
            else:
                if right is None or right>submit or g>=target:
                    raise ValueError(f'Missing actual R92 right anchor before frame {index}')
                elapsed = (wall-left)*(right_g-g)//(right-left)
                kind,expected = 'interval',min(g+elapsed,right_g-1)
                stats['clipped_right'] += wall==right
                stats['skipped_tick_frames'] += right_g-g>TICK
            if f.get('wifi_admit_kind')!=kind or admit!=expected:
                raise ValueError(f'Wi-Fi admission disagrees with R92 interval at frame {index}')
            stats[kind+'_frames'] += 1
            if index>1:
                prior = frames[index-2]
                if (g<prior['capture_sim_ns'] or wall<prior['capture_monotonic_ns']
                        or admit<prior['wifi_admit_ns']):
                    raise ValueError(f'Frame order changed at {index}')
                stats['aligned_ties'] += (kind=='interval' and g==prior['capture_sim_ns']
                                          and wall==prior['capture_monotonic_ns'])
        previous = target
    if (native.get('drain_ns')!=drain_at or native.get('final_ns')!=previous):
        raise ValueError('Gateway and native clock boundaries differ')
    for f in frames:
        step,rx,phase = f['wifi_step_ns'],f['wifi_rx_ns'],f.get('release_phase')
        if (step not in preceding or not preceding[step]<=rx<=step or rx<f['wifi_admit_ns']
                or phase not in ('open_ingress','closing_drain')
                or phase=='open_ingress' and (f['wifi_submit_drain'] or step>f['release_sim_ns'])):
            raise ValueError(f"Wrong receive or release step at frame {f['sequence']}")
    return stats


def coincidences(frames,end_ns):
    """Compare identical sets of business frames, including central sends."""
    batch = [f for f in frames if f['tcp_channel'] and START<=f['capture_sim_ns']<end_ns]
    result = dict(frames=len(batch))
    for name,key in [('capture','capture_sim_ns'),('admit','wifi_admit_ns')]:
        shared = 0
        for _,items in groupby(batch,itemgetter(key)):
            senders = [f['sender'] for f in items]
            if len(set(senders))>1:
                shared += len(senders)
        result[name+'_multi_sender_fraction'] = shared/len(batch) if batch else None
    return result


def timing(directory,frames,end_ns,native):
    """Frame IDs are global, native completions may arrive in any order."""
    projection = check_admissions(directory,frames,native)
    received = set()
    counts = Counter()
    delays,network,quantization,fifo,admission = [],[],[],[],[]
    offsets,coarse_tcp,admit_tcp,admit_release,write_wait = [],[],[],[],[]
    by_direction = {'uplink':[],'downlink':[]}
    with (directory/'txrx.csv').open() as stream:
        for entry in csv.DictReader(stream):
            row = {key:int(value) for key,value in entry.items()}
            i = row['id']
            if not 1<=i<=len(frames) or i in received:
                raise ValueError(f'Unexpected TCP receive ID {i}')
            received.add(i)
            frame = frames[i-1]
            arrival,step = row['rx_ns'],frame['wifi_step_ns']
            start,release = frame['capture_sim_ns'],frame['release_sim_ns']
            if (frame['sequence']!=i or frame['tx_mr3_sha256']!=frame['rx_mr3_sha256']
                    or any(row[k]!=frame[field] for k,field in (
                        ('flow','flow'),('src','sender'),('dst','receiver'),('channel','tcp_channel'),
                        ('seq','tcp_sequence'),('bytes','tcp_bytes'),('crc32','mr3_crc32'),
                        ('capture_ns','wifi_admit_ns'),('rx_ns','wifi_rx_ns')))
                    or not start<=row['capture_ns']<=row['write_ns']<=arrival<=step):
                raise ValueError(f'Native MR3 delivery mismatch at frame {i}')
            counts['mr3_bytes'] += row['bytes']
            if not row['channel']:
                counts['supervision'] += 1
                continue
            counts['business'] += 1
            counts['payload_bytes'] += frame['bytes']
            admit = row['capture_ns']
            if START<=admit<end_ns:
                counts['admitted'] += 1
                if arrival<end_ns:
                    admit_tcp.append(arrival-admit)
                if release<end_ns:
                    admit_release.append(release-admit)
                    write_wait.append(row['write_ns']-admit)
            if not START<=start<end_ns:
                continue
            offsets.append(admit-start)
            if arrival<end_ns:
                coarse_tcp.append(arrival-start)
            if release>=end_ns:
                counts['cross_end'] += 1
                continue
            delays.append(release-start)
            admission.append(row['write_ns']-start)
            network.append(arrival-row['write_ns'])
            quantization.append(step-arrival)
            fifo.append(release-step)
            by_direction['uplink' if row['src'] else 'downlink'].append(release-start)
            counts['active_payload'] += frame['bytes']
    if (len(received)!=len(frames) or not all(by_direction.values())
            or native['frames_in']!=len(frames) or native['frames_out']!=len(frames)
            or native['bytes_in']!=counts['mr3_bytes'] or native['bytes_out']!=counts['mr3_bytes']):
        raise ValueError('Incomplete native bidirectional TCP evidence')
    return dict(frames=len(frames),business=counts['business'],supervision=counts['supervision'],
                payload_bytes=counts['payload_bytes'],in_window_payload_bytes=counts['active_payload'],
                in_window=len(delays),cross_end=counts['cross_end'],delay_s=wire.distribution(delays),
                admission=projection,coincidences=coincidences(frames,end_ns),
                admitted_in_window=counts['admitted'],capture_to_admit_s=wire.distribution(offsets),
                capture_to_tcp_s=wire.distribution(coarse_tcp),admit_to_tcp_s=wire.distribution(admit_tcp),
                admit_to_release_s=wire.distribution(admit_release),admit_to_write_s=wire.distribution(write_wait),
                enqueue_s=wire.distribution(admission),tcp_s=wire.distribution(network),
                tick_s=wire.distribution(quantization),fifo_poll_s=wire.distribution(fifo),
                directions={k:wire.distribution(v) for k,v in by_direction.items()},
                scope='Simulation seconds. delay_s and enqueue_s start at coarse R92 capture. '
                      'admit_to_* start at ns-3 admission. TCP and release each require their own '
                      'endpoint in [G20,end). Coincidences use the same coarse-capture cohort. '
                      'Admission checks include supervision and drain. Business metrics exclude both.')


def verify(case,mode,seed):
    from . import evidence
    case = Path(case).resolve()
    audit = read(case.parent/'audit'/f'{case.name}.json')
    config = online_profile(mode,seed,audit['session'])
    gateway = audit['gateway']
    if gateway['wifi']!=config or gateway['clock_hub_business_messages']!=0:
        raise ValueError('Unexpected control hub use or Wi-Fi configuration')
    directory = case/'wifi'
    native = check_worker(directory,config,gateway['worker_pid'])
    stop = round(audit['actual_window']['end']*1e9)
    frames = read(case/'ros-delay-queue.json')['frames']
    result = timing(directory,frames,stop,native)
    if gateway['ns3_business_messages']!=result['business']:
        raise ValueError('Gateway and independent ns-3 receipt counts differ')
    return dict(result,air=evidence.verify(case,frames,audit))
