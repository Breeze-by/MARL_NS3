"""Join complete MR3 returns, published ROS data and native TCP receipts."""
from collections import Counter
import csv
import json
from pathlib import Path

from tools.tb_comm import limits, wire
from tools.tb_stable.native import mapping
from .radio import BACKEND, LINKS, ROOT, artifacts, profile


def read(path):
    return json.loads(path.read_bytes())


def install(mode,seed):
    from tools.tb_t98 import gateway_audit as audit

    check_tcp = audit.check_tcp
    def connections(gateway):
        check_tcp(gateway)
        connected, = audit.records(gateway,'tb_t98_tcp_connected')
        entry, = audit.records(gateway,'tb_wifi_profile')
        if (connected['links']!=LINKS or entry['profile']!=profile(mode,seed,entry['profile']['session'])
                or entry['worker_pid']<=0):
            raise ValueError('Missing ns-3 TCP endpoints or incorrect Wi-Fi profile')

    # Native TCP can have multiple writes in flight. Enforce original order
    # at release, not at submit. Leave all checks of CDR, Action, topology,
    # zero traffic on the clock/model hub and actual consumer use in force.
    audit.check_tcp = connections
    audit.check_fifo = limits.with_limits(audit.check_fifo,[
        ("'ROS_LOCAL_WALL_DELAY_FIFO'",repr(BACKEND)),
        ("previous_release > frame['tcp_sent_monotonic_ns']","previous_release > frame['release_monotonic_ns']"),
        ("'tcp_sent_monotonic_ns'","'wifi_submit_monotonic_ns'"),
        ("'tcp_received_monotonic_ns'","'wifi_return_monotonic_ns'"),
        ('Invalid D0 frame','Invalid Wi-Fi frame')])
    audit.check_gateway = limits.with_limits(audit.check_gateway,[
        ("'ROS_LOCAL_WALL_DELAY_FIFO'",repr(BACKEND)),
        ('ns3_business_messages=0,',"""clock_hub_business_messages=0,
        ns3_business_messages=sum(v for k,v in counts.items() if k not in SUPERVISION),
        wifi=ready['tb_wifi'],worker_pid=next(records(gateway,'tb_wifi_profile'))['worker_pid'],""")])


def check_worker(directory, config, pid):
    boot = read(directory/'worker.json')
    exit_row = read(directory/'exit.json')
    native = read(directory/'summary.json')
    files = artifacts()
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


def timing(directory,frames,end_ns,native):
    """Frame IDs are global, native completions may arrive in any order."""
    with (directory/'mobility.csv').open() as stream:
        steps = list(csv.DictReader(stream))
    if (not steps or int(steps[-1]['model_updates'])==0
            or sum(int(r['frames']) for r in steps)!=len(frames)):
        raise ValueError('Missing robot mobility or ns-3 admissions')
    received = set()
    counts = Counter()
    delays,network,quantization,fifo,admission = [],[],[],[],[]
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
                    or not start<=row['capture_ns']<=row['write_ns']<=arrival<=step
                    or frame['release_phase']!='closing_drain' and
                       (start!=row['capture_ns'] or step>release)):
                raise ValueError(f'Native MR3 delivery mismatch at frame {i}')
            counts['mr3_bytes'] += row['bytes']
            if not row['channel']:
                counts['supervision'] += 1
                continue
            counts['business'] += 1
            counts['payload_bytes'] += frame['bytes']
            if not 20_000_000_000<=start<end_ns:
                continue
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
                enqueue_s=wire.distribution(admission),tcp_s=wire.distribution(network),
                tick_s=wire.distribution(quantization),fifo_poll_s=wire.distribution(fifo),
                directions={k:wire.distribution(v) for k,v in by_direction.items()},
                scope='Simulation seconds. Robot business only, capture and release in [G20,end). '
                      'Delay = admission to first TCP write + TCP delivery + tick rounding + FIFO/poll wait.')


def verify(case,mode,seed):
    from . import evidence
    case = Path(case).resolve()
    audit = read(case.parent/'audit'/f'{case.name}.json')
    config = profile(mode,seed,audit['session'])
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
