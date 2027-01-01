"""Offline inventory for study/radio30. Run with python3 -B -m study.radio_flows.

flows.csv has one row for every registered MR3 flow, including zeros. Whole-run
counts include startup and shutdown. Active counts use ns-3 admission in
[G20,end), with bytes including the MR3 header but not TCP/IP or radio framing.
P95 requires TCP completion before end. TCP receipt is not application use.
flow_totals.csv pools all cars by arm and purpose, using total team time.
flow_runs.csv links the original per-frame ledger. local_ports.csv covers the
R92/robot bridges for the whole run, separate from all wireless counts.
air_types.csv retains per-node transmission attempts, including retransmits.
"""
from collections import Counter, defaultdict
import csv
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO as ROOT
sys.path.insert(0, str(ROOT))
from tools.tb_comm.wire import distribution
from tools.tb_compact.codec import FLOWS
from tools.tb_hold.traffic import route, stats
from tools.tb_rate.budget import NS, write
from tools.tb_rate.report import read
from tools.tb_t98.protocol import ROUTES, channel_for
from tools.tb_wifi.evidence import radio
from .radio import OUT, attempts


# net01/topic_wire.py, action_wire.py and bound_mask_wire.py.
TYPES = {
    'map': ('本车 SLAM 地图', 'nav_msgs/msg/OccupancyGrid'),
    'odom': ('融合里程计', 'nav_msgs/msg/Odometry'),
    'tf': ('动态坐标变换', 'tf2_msgs/msg/TFMessage'),
    'tf_static': ('静态安装与起点变换', 'tf2_msgs/msg/TFMessage'),
    'local_costmap/costmap': ('局部代价地图', 'nav_msgs/msg/OccupancyGrid'),
    'plan': ('Nav2 规划路径', 'nav_msgs/msg/Path'),
    'bound_mask': ('同伴禁行栅格及绑定状态', 'bound envelope + nav_msgs/msg/OccupancyGrid'),
    'peer_keepout_state': ('同伴状态与心跳', 'std_msgs/msg/String'),
    'peer_keepout_filter_info': ('禁行过滤器配置', 'nav2_msgs/msg/CostmapFilterInfo'),
    'shared_navigation/link_map': ('中央共享导航图', 'nav_msgs/msg/OccupancyGrid'),
    'feedback': ('导航进度反馈', 'nav2_msgs/action/NavigateToPose_FeedbackMessage'),
    'status': ('导航目标状态列表', 'action_msgs/msg/GoalStatusArray'),
    'readiness': ('车端动作接口就绪心跳', 'std_msgs/msg/Bool'),
    'merge_map_copy': ('中央融合图监督副本', 'nav_msgs/msg/OccupancyGrid'),
    'controller_records': ('中央控制日志监督副本', 'std_msgs/msg/String'),
}
for name, label, typ in (
        ('send_goal', '下发导航目标', 'nav2_msgs/action/NavigateToPose_SendGoal'),
        ('get_result', '获取导航结果', 'nav2_msgs/action/NavigateToPose_GetResult'),
        ('cancel_goal', '取消导航目标', 'action_msgs/srv/CancelGoal')):
    TYPES[name+'_request'] = (label+'请求', typ+'_Request')
    TYPES[name+'_response'] = (label+'应答', typ+'_Response')


def describe(flow):
    info = route(flow)
    purpose, robot = info['purpose'], info['robot']
    label, typ = TYPES[purpose]
    channel = channel_for(flow)
    source = target = f'/{robot}/{purpose}'
    if flow in (89,95):
        source = target = {89:'/merge_map',95:'/net01/controller_records'}[flow]
    elif purpose=='bound_mask':
        source, target = f'/net01/{robot}/peer_mask_bound', f'/{robot}/peer_keepout_mask'
    elif purpose=='peer_keepout_state':
        source = '/peer_keepout_state'
        if robot=='tb1':
            target = source
    elif purpose=='readiness':
        source, target = 'ActionWire.poll_readiness', 'ActionWire._set_ready'
    elif flow >= 200:
        suffix = purpose.removesuffix('_request').removesuffix('_response')
        source = target = f'/{robot}/navigate_to_pose/_action/{suffix}'
    central = f'10.22.0.1:{21000+channel}' if channel else '127.0.0.1:21000'
    peer = f'10.22.0.{channel+1}:{22000+channel}' if channel else '127.0.0.1:22000'
    src, dst = (peer,central) if info['direction']=='uplink' else (central,peer)
    return dict(flow=flow, **info, label=label, message=typ, source=source, destination=target,
                channel=channel, tcp_from=src, tcp_to=dst, zlib_if_smaller=flow in FLOWS)


def local_ports(base, gateway):
    for robot, data in gateway['robots'].items():
        ports = data.get('ports',data)
        for category in ('to_robot','to_sim','requests','responses'):
            inbound = category in ('to_robot','requests')
            src,dst = gateway['sim_domain'],ports['domain']
            for name,count in ports[category].items():
                yield dict(base, robot=robot, category=category, topic_or_service=name,
                           from_domain=src if inbound else dst, to_domain=dst if inbound else src,
                           all_count=count)


def collect(spec):
    base = {k:spec[k] for k in ('task','case','seed','session','arm')}
    task = ROOT/'local-runs'/spec['task']
    folder = task/spec['case']/'wifi'
    proof = read(task/'comm-audit'/(spec['case']+'.json'))
    run = dict(base, communication=proof.get('state','not_audited'))
    audit = read(task/'audit'/(spec['case']+'.json'))
    closure = read(task/'post-exit'/spec['case']/'proof.json')
    if not closure.get('copy_complete') or not (folder/'txrx.csv').is_file():
        return run, [], [], []
    gateway = audit.get('gateway',{})
    wifi = read(folder/'worker.json')['config']
    if (any(d and (d['session']!=int(spec['session']) or d['case']!=spec['case']) for d in (proof,audit))
            or proof and proof['tb_wifi']!=wifi or gateway and gateway['wifi']!=wifi
            or wifi['mode']!=spec['arm'] or wifi['seed']!=int(spec['seed']) or wifi['session']!=int(spec['session'])):
        raise ValueError(f'{task}: schedule differs from the communication audit')
    evidence = proof.get('evidence')
    base['communication'] = run['communication']
    end = round(closure['actual_window']['end']*NS)
    seconds = (end-20*NS)/NS
    air_window = evidence['air']['radio'] if evidence else radio(folder,end)
    total = read(folder/'summary.json')
    run.update(window_s=seconds, end_g=end/NS, ledger=str(folder/'txrx.csv'),
               clock_hub_business=gateway.get('clock_hub_business_messages'),
               graph_checks=gateway.get('graph_checks'), robot_ports_checks=gateway.get('robot_ports_checks'),
               continuity_errors=len(gateway['continuity']['errors']) if gateway else None,
               udp_sent=air_window['interference_sent'],udp_received=air_window['interference_received'],
               udp_sent_all=total['udp_sent'],udp_received_all=total['udp_received'])
    counts, delays = defaultdict(Counter), defaultdict(list)
    with (folder/'txrx.csv').open() as stream:
        for frame in csv.DictReader(stream):
            f, size = int(frame['flow']),int(frame['bytes'])
            admission, received = int(frame['capture_ns']),int(frame['rx_ns'])
            c = counts[f]
            c['all_frames'] += 1
            c['all_mr3_bytes'] += size
            if 20*NS<=admission<end:
                c['frames'] += 1
                c['mr3_bytes'] += size
                if received < end:
                    delays[f].append(received-admission)
                else:
                    c['cross_end'] += 1
    flows = []
    by_direction = defaultdict(Counter)
    for f in sorted(ROUTES):
        c, info = counts[f], describe(f)
        if gateway and (c['all_frames']!=gateway['frames_by_flow'].get(str(f),0)
                or c['all_mr3_bytes']!=gateway['mr3_bytes_by_flow'].get(str(f),0)):
            raise ValueError(f'{task}: unmatched gateway flow {f}')
        by_direction[info['direction']].update(c)
        latency = distribution(delays[f])
        flows.append(dict(base, **info, window_s=seconds, all_frames=c['all_frames'],
                          all_mr3_bytes=c['all_mr3_bytes'], **stats(c,seconds),
                          tcp_in_window=latency['n'],
                          tcp_p95_ms=latency['p95']*1000 if latency['n'] else None))
    business = by_direction['uplink']+by_direction['downlink']
    if evidence and (business['frames']!=evidence['admitted_in_window']
            or business['mr3_bytes']!=evidence['compact']['wire_mr3_bytes']
            or business['frames']-business['cross_end']!=evidence['admit_to_tcp_s']['n']
            or business['all_frames']!=evidence['business']
            or by_direction['loopback']['all_frames']!=evidence['supervision']):
        raise ValueError(f'{task}: inconsistent ns-3 totals')
    for direction,c in by_direction.items():
        run.update({direction+'_'+k:c[k] for k in ('all_frames','all_mr3_bytes','frames','mr3_bytes','cross_end')})
    air = []
    path = folder/'air-types.csv'
    if path.exists():
        with path.open() as stream:
            for record in csv.DictReader(stream):
                node = record['node']
                role = {'0':'AP','4':'competitor'}.get(node,'tb'+node)
                air.append(dict(base, role=role, **record, pcap=str(folder/f'tx{node}.pcap')))
    return run, flows, list(local_ports(base,gateway or read(folder.parent/'robot-ports.json'))), air


def totals(runs, flows):
    by_purpose = defaultdict(Counter)
    duration = Counter()
    for run in runs:
        if run['communication']=='VERIFIED':
            duration[run['arm']] += run['window_s']
    for row in flows:
        if row['communication']!='VERIFIED':
            continue
        key = row['arm'],row['direction'],row['purpose']
        by_purpose[key].update({k:row[k] for k in ('all_frames','all_mr3_bytes','frames','mr3_bytes','cross_end')})
    for (arm,direction,purpose),c in sorted(by_purpose.items()):
        ids = [str(f) for f in sorted(ROUTES) if route(f)['purpose']==purpose]
        yield dict(arm=arm,direction=direction,flow_ids=','.join(ids),purpose=purpose,
                   label=TYPES[purpose][0], window_s=duration[arm], all_frames=c['all_frames'],
                   all_mr3_bytes=c['all_mr3_bytes'], **stats(c,duration[arm]))


if __name__=='__main__':
    runs, flows, ports, air = [], [], [], []
    for spec in attempts():
        run, entries, local, types = collect(spec)
        runs.append(run)
        flows.extend(entries)
        ports.extend(local)
        air.extend(types)
    write(OUT/'flow_runs.csv',runs)
    write(OUT/'flows.csv',flows)
    write(OUT/'flow_totals.csv',list(totals(runs,flows)))
    write(OUT/'local_ports.csv',ports)
    write(OUT/'air_types.csv',air)
    print(len(flows),'MR3 flow rows,',len(ports),'local port rows,',len(air),'air type rows')
