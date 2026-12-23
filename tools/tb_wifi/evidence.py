"""Independent checks of real ns-3 MR3 bytes at the AP and intended STA.

PCAP timestamps are truncated to microseconds and include the association
offset. Trace and application times below are G nanoseconds unless labeled.
"""
from collections import Counter, defaultdict
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

from tools.tb_t98.protocol import HEADER, decode_header
from . import pcap


START = 20_000_000_000
GOALS = (220,240,260)
PLANS = (34,54,74)
MAPS = (21,41,61)
MASKS = (30,50,70)
SHARED = (33,53,73)
BITS = (117,234,351,468,702,936,1053,1170,1404,1560)


def duration_ns(mcs, size):
    # ns-3.40 VHT-SU, 80 MHz, one stream, long GI, one BCC encoder.
    # VhtPhy::GetSigBDuration returns zero for SU. Including a separate
    # VHT-SIG-B symbol adds 4000 ns to the model duration.
    return 36000 + 4000*math.ceil((16+8*size+6)/BITS[mcs])


def sample(directory):
    """First SendGoal admitted in the excerpt, otherwise a navigation frame."""
    fallback = None
    for _,_,batch in pcap.replay(directory/'replay.bin'):
        for capture,packet in batch:
            if capture<24_950_000_000:
                continue
            flow = HEADER.unpack_from(packet)[6]
            if flow in GOALS:
                return capture,packet
            if fallback is None and flow in (*PLANS,*MAPS,*SHARED):
                fallback = capture,packet
    return fallback


def fields(text):
    return dict(part.split('=',1) for part in text.split(';') if '=' in part)


def air_trace(directory, packet, tx, rx, app, offset):
    """Correlate one successful TCP segment with the native layer traces."""
    ident = app['id']
    chosen = defaultdict(list)
    ppdus = set()
    tx_node,rx_node = app['src'],app['dst']
    with (directory/'trace.csv').open() as stream:
        for line,r in enumerate(csv.DictReader(stream),2):
            event = r['event']
            if event in ('AppWrite','AppRead'):
                if r['detail']!=str(ident):
                    continue
            elif event in ('Channel','PhyStateTx'):
                if r['ppdu'] not in ppdus:
                    continue
                if event=='Channel' and fields(r['detail'])['dst']!=str(rx_node):
                    continue
            elif ((r['sport'],r['dport'],r['tcp_seq'],r['tcp_bytes']) !=
                  (str(rx['sport']),str(rx['dport']),str(rx['tcp_seq']),str(len(rx['payload'])))
                  or (event not in ('TcpRx','TcpTx') and r['ip_id']!=str(rx['ip_id']))):
                continue
            if int(r['ns'])-int(r['g_ns'])!=offset:
                raise ValueError('Unexpected ns-3 time offset')
            if event=='PhyTxPsduBegin':
                ppdus.add(r['ppdu'])
            chosen[event].append(dict(r,line=line))

    def at(kind,stamp):
        hit, = [r for r in chosen[kind] if 0<=int(r['ns'])-stamp<1000]
        return hit

    sent,received = at('PhyTxPsduBegin',tx['ns']),at('MonitorSnifferRx',rx['ns'])
    ppdu = sent['ppdu']
    state, = [r for r in chosen['PhyStateTx'] if r['ppdu']==ppdu]
    channel, = [r for r in chosen['Channel'] if r['ppdu']==ppdu]
    distance = float(fields(channel['detail'])['distance_m'])
    flight = int(fields(channel['detail'])['propagation_ns'])
    signal = float(channel['power_dbm'])
    power = float(sent['power_dbm'])
    formula = duration_ns(tx['mcs'],int(sent['psdu_bytes']))
    if (sent['mode']!=f"VhtMcs{tx['mcs']}" or int(sent['node'])!=tx_node
            or int(received['node'])!=rx_node or sent['mac_src']!=tx['mac_src']
            or sent['mac_dst']!=tx['mac_dst'] or int(sent['mac_seq'])!=tx['mac_seq']
            or int(sent['retry'])!=tx['retry'] or int(state['duration_ns'])!=formula
            or int(sent['duration_ns'])!=formula or state['g_ns']!=sent['g_ns']
            or int(received['g_ns'])!=int(sent['g_ns'])+formula+flight
            or abs(round(distance/299792458*1e9)-flight)>1
            or abs(signal-float(received['power_dbm']))>.01 or abs(signal-rx['signal_dbm'])>.51):
        raise ValueError('Wi-Fi packet, PHY, channel or timing discrepancy')
    for kind,key in [('AppWrite','write_ns'),('AppRead','rx_ns')]:
        event, = chosen[kind]
        if (int(event['g_ns']),int(event['tcp_seq']),int(event['tcp_bytes'])) != (
                app[key],app['tcp_seq'],len(packet)):
            raise ValueError(f'Incorrect application stream offset at {kind}')
    # Sequence numbers are assigned by the Tx machinery after MAC enqueue.
    for kind in ('TcpTx','IpTx','MacTx','Enqueue','PhyTxEnd','PhyRxBegin','PhyRxEnd','MacRx','IpRx','TcpRx'):
        if not chosen[kind]:
            raise ValueError(f'Missing trace {kind} on the selected TCP segment')
    events = {k:[dict(line=r['line'],g_ns=int(r['g_ns']),uid=int(r['uid'])) for r in values]
              for k,values in chosen.items()}
    draws = [dict(g_ns=int(r['g_ns']),ppdu=int(r['ppdu']),retry=int(r['retry']),**fields(r['detail']))
             for r in chosen['PhyTxPsduBegin']]
    return dict(air_start_ns=int(sent['g_ns']),ppdu=int(ppdu),psdu_bytes=int(sent['psdu_bytes']),
                aggregate_count=int(sent['n_mpdus']),phy_duration_ns=int(state['duration_ns']),
                model_duration_ns=formula,with_sig_b_ns=formula+4000,distance_m=distance,
                propagation_ns=flight,tx_dbm=power,rx_dbm=signal,
                noise_dbm=float(received['noise_dbm']),tx_history=draws,trace=events)


def verify_packet(directory, packet, app, summary):
    tx_node,rx_node,c = app['src'],app['dst'],app['channel']
    ports = (21000+c,22000+c) if not tx_node else (22000+c,21000+c)
    outgoing = list(pcap.packets(directory/f'node{tx_node}.pcap'))
    incoming = list(pcap.packets(directory/f'node{rx_node}.pcap'))
    sent = pcap.stream(outgoing,*ports,app['tcp_seq'],packet)
    received = pcap.stream(incoming,*ports,app['tcp_seq'],packet)
    rx = received[0]
    key = ('mac_src','mac_dst','mac_seq','ip_src','ip_dst','ip_id','tcp_seq','retry','payload')
    tx = next(r for r in reversed(sent) if r['ns']<=rx['ns'] and all(r[k]==rx[k] for k in key))
    if (tx['rx'] or not rx['rx'] or tx['ip_src']!=f'10.22.0.{tx_node+1}'
            or tx['ip_dst']!=f'10.22.0.{rx_node+1}' or tx['mac_src']!=summary['stats'][tx_node]['mac']
            or rx['mac_dst']!=summary['stats'][rx_node]['mac']
            or (tx['freq_mhz'],tx['width_mhz'],tx['nss'],tx['gi_ns'],tx['mcs'])!=(5210,80,1,800,summary['mcs'])):
        raise ValueError('Wrong Wi-Fi addresses or radio profile')
    ack = pcap.mac_ack(incoming,rx)
    acked = next((r for r in outgoing if r['rx'] and r['kind']=='tcp'
                  and (r['dport'],r['sport'])==ports and r['flags']&16
                  and r['tcp_ack']>=app['tcp_seq']+len(packet) and r['ns']>=rx['ns']),None)
    path = air_trace(directory,packet,tx,rx,app,summary['offset_ns'])
    prediction = path['tx_dbm']-46.78453768787386-20*math.log10(path['distance_m'])-summary['loss_db']
    if abs(prediction-path['rx_dbm'])>.01:
        raise ValueError('Recorded signal does not follow the configured log-distance loss')
    return dict(tx_node=tx_node,rx_node=rx_node,matching_bytes=len(packet),
                tx_records=[r['record'] for r in sent],rx_records=[r['record'] for r in received],
                mac_reply=ack,tcp_ack={k:acked[k] for k in ('record','ns','tcp_ack')} if acked else None,
                sample_tx={k:v for k,v in tx.items() if k!='payload'},sample_segment_bytes=len(tx['payload']),
                sample_rx_record=rx['record'],sample_rx_ns=rx['ns'],predicted_dbm=prediction,**path)


def application(directory,frames,audit,summary):
    picked = sample(directory)
    if not picked:
        return dict(status='no_navigation_frame_in_capture')
    capture,packet = picked
    _,_,channel,src,dst,session,flow,ident,seq,rpc,_,_,size = HEADER.unpack_from(packet)
    frame = frames[ident-1]
    decode_header(packet,audit['session'],channel,bool(src),seq)
    if (sha256(packet).hexdigest()!=frame['tx_mr3_sha256']
            or sha256(packet[HEADER.size:]).hexdigest()!=frame['rx_cdr_sha256']
            or (ident,seq,rpc,flow,capture,size)!=(frame['sequence'],frame['tcp_sequence'],
                frame['rpc_id'],frame['flow'],frame['wifi_admit_ns'],frame['bytes'])):
        raise ValueError('Captured replay bytes do not match the gateway')
    with (directory/'txrx.csv').open() as stream:
        app = next({k:int(v) for k,v in r.items()} for r in csv.DictReader(stream) if int(r['id'])==ident)
    if (app['capture_ns']!=capture or app['rx_ns']!=frame['wifi_rx_ns']
            or not capture<=app['write_ns']<=app['rx_ns']):
        raise ValueError('Replay admission and native TCP timeline disagree')
    evidence = dict(frame=app,session=session,rpc=rpc,mr3_sha256=frame['tx_mr3_sha256'],
                    cdr_sha256=frame['rx_cdr_sha256'],release_ns=frame['release_sim_ns'],
                    capture_sim_ns=frame['capture_sim_ns'],wifi_admit_ns=capture,
                    admit_to_tcp_s=(app['rx_ns']-capture)/1e9)
    if app['rx_ns']>=26_500_000_000:
        return dict(evidence,status='outside_capture')
    evidence['pcap'] = verify_packet(directory,packet,app,summary)
    if flow in GOALS:
        # The real NavigateToPose SendGoal CDR begins with encapsulation and UUID.
        uid = packet[HEADER.size+4:HEADER.size+20].hex()
        action = audit['actions'][uid]
        ports = audit['gateway']['robots'][f'tb{dst}']['ports']
        accepted, = [e for e in ports['motion']['events'] if e['kind']=='accepted' and e['uuid']==uid]
        response, = [e for e in frames if e['flow']==flow+1 and e['rpc_id']==rpc]
        if (action['robot']!=f'tb{dst}' or not action['accepted'] or not any(
                call['uuid']==uid and call['service'].endswith('/send_goal') and call['accepted']
                for call in ports['action_calls'])):
            raise ValueError('No actual corresponding Nav2 goal acceptance')
        evidence.update(uuid=uid,robot=action['robot'],decision=action['decision_id'],
                        request_g=action['request_g'],target=action['goal'],accepted_ns=accepted['sim_ns'],
                        reply_capture_sim_ns=response['capture_sim_ns'],
                        reply_wifi_admit_ns=response['wifi_admit_ns'],reply_tcp_rx_ns=response['wifi_rx_ns'],
                        reply_frame=response['sequence'],reply_release_ns=response['release_sim_ns'],
                        hq_reply_g=action['response_g'])
    return dict(evidence,status='verified_goal' if flow in GOALS else 'verified_navigation_frame')


def timing(frames, end_ns):
    """Keep historical per-flow timing from the coarse capture clock.
    The independent admission-to-TCP distribution is in audit.timing.
    """
    counts,volume = Counter(),Counter()
    delays = defaultdict(list)
    for r in frames:
        t = r['capture_sim_ns']
        if not START<=t<end_ns:
            continue
        flow = r['flow']
        if not r['tcp_channel']:
            counts['supervision']+=1
            volume['supervision']+=r['tcp_bytes']
            continue
        kind = ('local_map' if flow in MAPS else 'shared_map' if flow in SHARED
                else 'mask' if flow in MASKS else 'plan' if flow in PLANS
                else 'goal' if flow in GOALS else 'other')
        for k in ('business','uplink' if r['sender'] else 'downlink',kind):
            counts[k]+=1
            volume[k]+=r['tcp_bytes']
            if r['wifi_rx_ns']<end_ns:
                delays[k].append(r['wifi_rx_ns']-t)
    result = {}
    for k,data in delays.items():
        data.sort()
        n = len(data)
        result[k] = dict(in_window=n,p50_ms=data[(50*n-1)//100]/1e6,
                         p95_ms=data[(95*n-1)//100]/1e6,max_ms=data[-1]/1e6)
    return (dict(offered_frames=counts,mr3_bytes=volume,
                 mbps={k:v*8000/(end_ns-START) for k,v in volume.items()}),result)


def radio(directory,end_ns):
    rows = {}
    with (directory/'ticks.csv').open() as stream:
        for r in csv.DictReader(stream):
            if int(r['end_ns'])>end_ns:
                break
            rows[int(r['node'])] = r
    if set(rows)!=set(range(5)) or len({r['end_ns'] for r in rows.values()})!=1:
        raise ValueError('Incomplete per-radio measurement interval')
    stop = int(rows[0]['end_ns'])
    devices = [rows[i] for i in range(4)]
    totals = {k:sum(int(row[k]) for row in devices) for k in (
        'tx_ppdu','tx_air_ns','data_mpdu','retries','acked','mac_drop','phy_rx_drop','cw_draws','tcp_retx')}
    stations = {}
    for i in (1,2,3):
        n = int(rows[i]['rx_signal_n'])
        stations[f'tb{i}'] = dict(inbound_data=n,mean_dbm=float(rows[i]['rx_signal_sum_dbm'])/n if n else None)
    return dict(end_ns=stop,ap_and_robots=totals,sta=stations,
                interference_sent=int(rows[4]['udp_sent']),interference_received=int(rows[0]['udp_received']),
                interference_air_ns=int(rows[4]['tx_air_ns']),
                retry_fraction=totals['retries']/totals['data_mpdu'],
                max_queue=max(int(r['max_queue']) for r in devices))


def verify(case,frames=None,audit=None):
    case = Path(case)
    directory = case/'wifi'
    if frames is None:
        frames = json.loads((case/'ros-delay-queue.json').read_bytes())['frames']
    if audit is None:
        audit = json.loads((case.parent/'audit'/f'{case.name}.json').read_bytes())
    end = round(audit['actual_window']['end']*1e9)
    summary = json.loads((directory/'summary.json').read_bytes())
    load,link = timing(frames,end)
    return dict(wire_load=load,link_timing=link,radio=radio(directory,end),
                e2e=application(directory,frames,audit,summary),
                scope='Offered MR3 captures from G20 until autonomy end. Link delay to ns-3 TCP read '
                      'for in-window receipts. Radio counters through last completed tick. '
                      'PCAP ns includes 2s pre-association. Backoff is last BE draw, not frame latency.')
