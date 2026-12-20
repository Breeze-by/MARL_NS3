"""Post-exit evidence for the Waffle gateway and the three robot domains."""
from collections import Counter, defaultdict
import math
from pathlib import Path

from tools.analyze_consumer_trace import PublicationIndex, publication_candidates
from tools.exp02.analyze import jsonl
from tools.exp02.run import post_case
from tools.exp05.maps_audit import read
from .gateway import ROUTES, check_route
from .motion import REVISION, motion_period_ns
from .cadence import HQ_REVISION, STATIC_TF
from .transport import ROBOT_DOMAINS, TRANSPORT


ROBOTS = ('tb1', 'tb2', 'tb3')
UP = {1:'map', 2:'odom', 3:'tf', 4:'tf_static', 5:'local_costmap/costmap', 14:'plan'}
SHARED = 'shared_navigation/link_map'
SUPERVISION = {89:'/merge_map', 95:'/net01/controller_records'}
JOURNAL = {'fixed_startup_initialized', 'rl_halt_requested', 'rl_actual_nav2_goal_request',
           'rl_actual_nav2_goal_response', 'rl_actual_nav2_goal_result'}


def records(gateway, kind):
    return (row for row in gateway['records'] if row['kind'] == kind)


def check_tcp(gateway):
    connected, = records(gateway, 'tb_t98_tcp_connected')
    links = connected['links']
    ports = {(link['central_port'], link['peer_port']) for link in links}
    if (connected['schema'] != 'MR3/1' or len(links) != 4
            or {link['channel'] for link in links} != {0, 1, 2, 3}
            or len(ports) != 4 or any(not 0 < a <= 65535 or not 0 < b <= 65535 or a == b
                                      for a, b in ports)):
        raise ValueError('Expected three distinct robot TCP connections and one supervisor connection')


def check_fifo(gateway, queue, session):
    """Join the ordered admissions to completed receives, including late cleanup RPCs."""
    from .protocol import HEADER, MAX_BODY, channel_for

    if (queue['schema'] != 'ros-local-wall-delay-fifo-v1' or queue['delay_ns'] != 0
            or queue['close']['admitted_frames_pending'] != 0 or gateway['mode'] != 'A'
            or gateway['failure'] is not None or gateway['hub_deliveries']):
        raise ValueError('Not a clean D0 gateway')
    counts, sizes = Counter(), Counter()
    requests, responses = Counter(), Counter()
    sequences = Counter()
    previous_capture = previous_release = previous_arrival = 0
    frames = queue['frames']
    for seq, (frame, event) in enumerate(zip(frames, records(gateway, 'destination_complete_message'),
                                            strict=True), 1):
        flow, rpc = frame['flow'], frame['rpc_id']
        meta = event['meta']
        check_route(frame['sender'],frame['receiver'],flow,rpc,session)
        channel = channel_for(flow)
        direction = channel, frame['sender']
        sequences[direction] += 1
        if ((frame['sequence'], meta['native_id']) != (seq, seq)
                or any(frame[k] != meta[k] for k in ('sender','receiver','flow',
                                                      'tcp_channel','tcp_sequence','tcp_bytes'))
                or meta['session_id'] != session or frame['tcp_channel'] != channel
                or frame['tcp_sequence'] != sequences[direction]
                or not 0 < frame['bytes'] <= MAX_BODY
                or frame['tcp_bytes'] != HEADER.size + frame['bytes']
                or rpc != event['rpc_id']
                or frame['bytes'] != event['cdr_bytes'] or meta['bytes'] != frame['bytes'] + 8
                or meta['backend'] != 'ROS_LOCAL_WALL_DELAY_FIFO'
                or previous_release > frame['tcp_sent_monotonic_ns']
                or previous_arrival > meta['endpoint_receive_monotonic_ns']
                or not (previous_capture <= meta['endpoint_capture_monotonic_ns']
                        <= frame['capture_monotonic_ns'] == frame['due_monotonic_ns']
                        <= frame['tcp_sent_monotonic_ns'] <= frame['tcp_received_monotonic_ns']
                        <= frame['release_monotonic_ns'] <= meta['endpoint_receive_monotonic_ns']
                        <= event['monotonic_ns'])):
            raise ValueError(f'Invalid D0 frame {seq}, flow {flow}')
        previous_capture = frame['capture_monotonic_ns']
        previous_release = frame['release_monotonic_ns']
        previous_arrival = event['monotonic_ns']
        counts[flow] += 1
        sizes[flow] += frame['bytes']
        if flow >= 200 and flow % 20 < 6:
            if flow % 2:
                responses[flow-1, rpc] += 1
            else:
                requests[flow, rpc] += 1
    if requests != responses or any(n != 1 for n in requests.values()):
        raise ValueError('Unpaired or duplicated Action RPC')
    captures = records(gateway, 'action_CDR_capture')
    arrivals = records(gateway, 'action_CDR_actual_destination')
    for f, src, dst in zip((f for f in frames if f['flow'] >= 200), captures, arrivals, strict=True):
        if (any(src[k] != f[k] for k in ('sender','receiver','flow','rpc_id'))
                or dst['rpc_id'] != f['rpc_id'] or dst['meta']['native_id'] != f['sequence']
                or src['monotonic_ns'] > dst['meta']['endpoint_capture_monotonic_ns']
                or dst['meta']['endpoint_receive_monotonic_ns'] > dst['monotonic_ns']
                or src['cdr_bytes'] != f['bytes'] or src['cdr_sha256'] != dst['cdr_sha256']):
            raise ValueError('Action CDR changed across the gateway')
    return counts, sizes, requests


def map_key(row, stamp, with_identity):
    if not with_identity:
        return stamp
    identity = row.get('grid_identity')
    if not identity:
        raise ValueError('Shared navigation grid missing its content identity')
    return stamp, identity


def check_topics(gateway, queue, case, with_identity=False):
    topics = dict(SUPERVISION)
    for i, robot in enumerate(ROBOTS, 1):
        topics.update({20*i+k:f'/{robot}/{v}' for k,v in
                       {**UP, 12:'peer_keepout_filter_info', 13:SHARED}.items()})
        topics[20*i+11] = '/peer_keepout_state'
    stamps = defaultdict(list)
    for side, dest in [('C','R'), ('R','C')]:
        # Closing the FIFO blocks periodic admissions while already queued RPCs drain.
        # A refused callback may still carry the previous direct_native_id.
        sent = (r for r in gateway['topics'][side]['captured']
                if r['endpoint_capture_monotonic_ns'] < queue['close']['begin_monotonic_ns'])
        frames = (f for f in queue['frames'] if f['flow'] in topics and (f['sender']==0)==(side=='C'))
        for frame, src, dst in zip(frames, sent, gateway['topics'][dest]['delivered'], strict=True):
            flow = frame['flow']
            target = f"/tb{frame['receiver']}/peer_keepout_state" if flow in (51,71) else topics[flow]
            if (src['flow'] != flow or dst['flow'] != flow or src['source_topic'] != topics[flow]
                    or src['direct_native_id'] != frame['sequence'] or dst['native_id'] != frame['sequence']
                    or src['bytes'] != frame['bytes'] or dst['cdr_bytes'] != frame['bytes']
                    or src['cdr_sha256'] != dst['cdr_sha256'] or not dst['publisher_returned']
                    or dst['gateway_publication_topic'] != target or dst['gateway_publication_side'] != dest):
                raise ValueError(f'Missing or incorrect publication on flow {flow}')
            if flow % 20 in (13,14):
                stamps[topics[flow]].append(map_key(src,src['source_stamp_ns'],
                                                   with_identity and flow%20 == 13))
    manifest = read(case/'central-map-capture/index.json')
    if (manifest['capture_side'],manifest['central_application_domain']) != ('C',91) or not manifest['samples']:
        raise ValueError('Expected actual C91 central captures')
    central = (r for r in gateway['topics']['C']['captured'] if r['flow']==89)
    for row, saved in zip(central, manifest['samples'], strict=True):
        if (row['capture_side'],row['central_application_domain']) != ('C',91) or any(
                row[k] != saved[k] for k in ('capture_node_sim_ns','direct_native_id','cdr_sha256')):
            raise ValueError('Central samples differ from flow 89 captures')
    return stamps


def phase(sim_ns, end_ns):
    return 'preflight' if sim_ns < 20_000_000_000 else 'autonomy' if sim_ns < end_ns else 'poststop'


def occurrence_check(label, published, admitted, errors):
    """Compare full ordered occurrences before attributing gaps to source phases."""
    phases = {key:Counter() for key in ('preflight','autonomy','poststop')}
    ranges = defaultdict(set)
    for when, key in published:
        ranges[key].add(when)
    position = ambiguous = 0
    for when, key in published:
        phases[when]['source'] += 1
        if position < len(admitted) and admitted[position] == key:
            position += 1
        elif len(ranges[key]) > 1:
            ambiguous += 1
        else:
            phases[when]['unmatched'] += 1
    if position != len(admitted):
        errors.append(f'{label}: duplicate, reordered or unknown destination occurrence')
    if ambiguous or phases['preflight']['unmatched'] or phases['autonomy']['unmatched']:
        errors.append(f'{label}: unmatched source before stop or ambiguous boundary')
    return dict(phases=phases, matched_in_order=position, received=len(admitted),
                unresolved_phase=ambiguous)


def check_masks(case, gateway, queue, session, ports, continuity):
    """Prove each publication, not just the subset already visible in the FIFO."""
    errors, end = continuity['errors'], continuity['end_sim_ns']
    peer = read(case/'peer-recording-saved.json')
    saved = read(case/'bound-mask-recording-saved.json')
    states = list(jsonl(case/'peer-keepout.jsonl'))
    expected = list(range(1,len(states)+1))
    if (not peer['saved'] or not saved['saved'] or peer['rows'] != len(states)
            or peer['last_sequence'] != len(states) or saved['mask_records'] != 3*len(states)
            or saved['pending_undelimited_masks'] or [r['sequence'] for r in states] != expected):
        errors.append('Incomplete peer keepout source sequence or shutdown marker')
    source = defaultdict(dict)
    for row in jsonl(case/'bound-mask-publications.jsonl'):
        robot, state = row['robot'], row['bound_state']
        seq = state['sequence']
        if (robot not in ROBOTS or row['session_id'] != session or seq in source[robot]
                or not 1 <= seq <= len(states)
                or any(state[k] != states[seq-1][k] for k in ('sequence','generated_sim','ready'))):
            errors.append(f'{robot}: wrong or duplicate source mask {seq}')
        source[robot][seq] = row
    admitted = defaultdict(list)
    ingress = list(records(gateway,'tb_t98_mask_ingress'))
    if not ingress:
        errors.append('Missing bound mask ingress trace')
    witnesses = {e['native_id']:e for e in ingress}
    if len(ingress) != len(witnesses):
        errors.append('Duplicate bound mask ingress identity')
    accepted = Counter()
    frames = (f for f in queue['frames'] if f['flow'] in (30,50,70))
    for frame, row in zip(frames, gateway['bound_masks'], strict=True):
        robot = f"tb{frame['receiver']}"
        binding, native = row['binding'], row['native']
        seq = binding['bound_state']['sequence']
        if (native['native_id'] != frame['sequence'] or native['flow'] != frame['flow']
                or native['receiver'] != frame['receiver'] or source[robot].get(seq) != binding):
            raise ValueError(f'{robot}: bound mask {seq} differs from FIFO or central publication')
        entry = witnesses.pop(frame['sequence'],None)
        if ingress and (entry is None or (entry['robot'],entry['sequence'],entry['mask_cdr_sha256']) != (
                robot,seq,binding['mask_cdr_sha256'])):
            errors.append(f'{robot}: incorrect ingress witness for mask {seq}')
        admitted[robot].append(row)
    if witnesses:
        errors.append('Unmatched bound mask ingress witnesses')
    continuity['masks'] = {}
    for i, robot in enumerate(ROBOTS,1):
        published, incoming = source[robot], admitted[robot]
        port = ports[robot]
        ids = [x['binding']['bound_state']['sequence'] for x in incoming]
        if list(published) != expected or ids != sorted(set(ids)):
            errors.append(f'{robot}: missing, duplicate or reordered mask sequence')
        phases = {key:Counter() for key in ('preflight','autonomy','poststop')}
        missing = {key:[] for key in phases}
        stage = {seq:phase(round(r['bound_state']['generated_sim']*1e9),end) for seq,r in published.items()}
        queued = set(ids)
        for seq, when in stage.items():
            phases[when]['source'] += 1
            if seq not in queued:
                missing[when].append(seq)
        if missing['preflight'] or missing['autonomy']:
            errors.append(f'{robot}: missing gateway masks {missing}')
        accepted_rows, rejected_unready, rejected_other = [], [], []
        for seq,row in zip(ids,incoming):
            when = stage[seq]
            part = phases[when]
            part['enqueued'] += 1
            part['received'] += 1
            ready = row['binding']['bound_state']['ready']
            if row['accepted']:
                if not ready:
                    errors.append(f'{robot}: accepted unready mask {seq}')
                accepted[robot] += 1
                accepted_rows.append((seq,row))
                part['accepted'] += 1
            else:
                part['rejected'] += 1
                if when == 'preflight' and not ready and not accepted_rows:
                    rejected_unready.append(seq)
                else:
                    rejected_other.append(seq)
                    if when != 'poststop':
                        errors.append(f'{robot}: unexpected mask rejection {seq}')
        hashes = port.get('mask_cdr_sha256',[])
        times = port.get('mask_publish_monotonic_ns',[])
        sim = port.get('mask_publish_sim_ns',[])
        if not hashes or not len(hashes) == len(times) == len(sim) == port['to_robot'][f'/{robot}/peer_keepout_mask']:
            errors.append(f'{robot}: incomplete mask bridge records')
        published_hashes = {x['mask_cdr_sha256']:seq for seq,x in published.items()}
        if len(published_hashes) != len(published):
            errors.append(f'{robot}: ambiguous bound mask identity')
        bridge_ids = [published_hashes.get(h) for h in hashes]
        if None in bridge_ids or bridge_ids != sorted(set(bridge_ids)):
            errors.append(f'{robot}: unknown, duplicate or reordered mask on robot port')
        bridge_times = {s:(t,g) for s,t,g in zip(bridge_ids,times,sim)}
        if set(bridge_ids) - {seq for seq,row in accepted_rows}:
            errors.append(f'{robot}: robot bridge forwarded a non-accepted mask')
        missing_bridge = {key:[] for key in phases}
        max_age = dict(odom_s=0., correction_s=0., guard_to_bridge_wall_ms=0.)
        offsets = []
        for seq,row in accepted_rows:
            when = stage[seq]
            if seq not in bridge_times:
                if 'mask_cdr_sha256' in port:
                    missing_bridge[when].append(seq)
            else:
                t, stamp = bridge_times[seq]
                delay = (t-row['accept_bound_after_monotonic_ns'])/1e6
                if delay < 0:
                    errors.append(f'{robot}: mask {seq} forwarded before guard acceptance')
                phases[when]['bridge_forwarded'] += 1
                if stamp is None:
                    phases[when]['missing_clock'] += 1
                    errors.append(f'{robot}: unmeasured bridge clock for mask {seq}')
                    continue
                state = row['binding']['bound_state']
                offsets.append(stamp-round(state['generated_sim']*1e9))
                odom = stamp/1e9 - min(state['odom_stamps'][r] for r in ROBOTS)
                correction = stamp/1e9 - min(state['correction_stamps'][r] for r in ROBOTS)
                max_age['guard_to_bridge_wall_ms'] = max(max_age['guard_to_bridge_wall_ms'],delay)
                max_age['odom_s'] = max(max_age['odom_s'],odom)
                max_age['correction_s'] = max(max_age['correction_s'],correction)
                if odom > .70+1e-6 or correction > .85+1e-6:
                    errors.append(f'{robot}: stale sources at bridge for mask {seq}')
        if missing_bridge['preflight'] or missing_bridge['autonomy']:
            errors.append(f'{robot}: missing accepted robot port masks {missing_bridge}')
        health = [x['cdr_sha256'] for x in gateway['topics']['C']['captured']
                  if x['flow'] == i*20+11 and x['endpoint_capture_monotonic_ns'] < queue['close']['begin_monotonic_ns']]
        health_check = occurrence_check(f'{robot} health',
            [(stage[s],p['health_cdr_sha256']) for s,p in published.items()],health,errors)
        continuity['masks'][robot] = dict(phases=phases, missing_gateway=missing,
            missing_bridge=missing_bridge if 'mask_cdr_sha256' in port else None, max_age=max_age if offsets else None,
            bridge_clock_minus_generated_ns=[min(offsets),max(offsets)] if offsets else None,
            startup_not_ready_rejections=rejected_unready,other_rejections=rejected_other,health=health_check)
    if set(accepted) != set(ROBOTS):
        raise ValueError('Missing accepted masks')
    return accepted


def check_uplinks(case, gateway, close_ns, continuity):
    """Join independent R92 observer takes with gateway takes across the entire run."""
    summary = read(case/'source-observer-measurement.json')
    errors, end = continuity['errors'], continuity['end_sim_ns']
    observed, captured = defaultdict(dict), defaultdict(dict)
    stats = continuity['uplinks'] = {}

    def group(row, target):
        topic, key = row['topic'], row['metadata']['source_timestamp']
        if not key or key in target[topic]:
            errors.append(f'{topic}: unknown or duplicate DDS source time {key}')
        target[topic][key] = phase(row['after']['sim_ns'],end)

    n = 0
    for n, row in enumerate(jsonl(case/'source-observer-takes.jsonl'),1):
        if row['take_seq'] != n:
            raise ValueError('Incomplete R92 source observer trace')
        group(row,observed)
    if n != summary['rows'] or set(observed) != {f'/{r}/{UP[k]}' for r in ROBOTS for k in (1,2,3,4)}:
        errors.append('Missing R92 source observer evidence')
    for row in gateway['topics']['R']['captured']:
        if row['endpoint_capture_monotonic_ns'] < close_ns and row['flow'] % 20 in (1,2,3,4):
            take = row['source_take']
            if not take or take['topic'] != row['source_topic']:
                raise ValueError('Missing or mixed gateway source metadata')
            group(take,captured)
    for topic, source in observed.items():
        arrivals = captured[topic]
        missing = Counter(source[k] for k in source.keys()-arrivals.keys())
        stats[topic] = dict(observed=Counter(source.values()), unmatched_observer=missing,
                            gateway_only=Counter(arrivals[k] for k in arrivals.keys()-source.keys()))
        if missing['autonomy'] or missing['preflight']:
            errors.append(f'{topic}: independent source without gateway capture before stop')


def check_feedback(gateway, ports, continuity):
    """Use the clock observed at the gateway, not the later arrival of a feedback packet."""
    errors = continuity['errors']
    clocks = list(records(gateway,'actual_R_clock_relayed_C'))
    start, stop = (next((r['R_callback_capture_monotonic_ns'] for r in clocks if r['gazebo_ns'] >= bound),None)
                   for bound in (20_000_000_000,continuity['end_sim_ns']))
    if start is None or stop is None:
        errors.append('Missing gateway clock boundary for feedback attribution')
        return
    captured = defaultdict(list)
    for row in records(gateway,'action_CDR_capture'):
        if row['flow'] % 20 == 6:
            captured[row['sender']].append(row['cdr_sha256'])
    stats = continuity['feedback'] = {}
    for i, robot in enumerate(ROBOTS,1):
        port = ports[robot]
        src = [('preflight' if t < start else 'autonomy' if t < stop else 'poststop',digest)
               for t,digest in port['feedback_publications']]
        if len(src) != port['to_sim'][f'/{robot}/navigate_to_pose/_action/feedback']:
            errors.append(f'{robot}: feedback publication witness count mismatch')
        stats[robot] = occurrence_check(f'{robot} feedback',src,captured[i],errors)


def check_status(gateway, ports, continuity, stop_ns, close_ns):
    """Join each R92 status publication to its raw gateway capture, including cancellation."""
    from .transport_qos import STATUS

    start_ns = next(r['R_callback_capture_monotonic_ns'] for r in records(gateway,'actual_R_clock_relayed_C')
                    if r['gazebo_ns'] >= 20_000_000_000)
    if not start_ns <= stop_ns <= close_ns:
        raise ValueError('Inconsistent action status phase boundaries')
    captures = defaultdict(list)
    for row in records(gateway,'action_CDR_capture'):
        if row['flow']%20 == 7:
            captures[row['sender']].append(row)
    summary = continuity['action_status'] = {}
    for i, robot in enumerate(ROBOTS,1):
        port = ports[robot]
        source = port['status_publications']
        topic = f'/{robot}/navigate_to_pose/_action/status'
        if port['status_depth'] != STATUS.depth or len(source) != port['to_sim'][topic]:
            raise ValueError(f'{topic}: incomplete status publication evidence')
        rows = captures[i]
        phases = defaultdict(Counter)
        matched, previous = 0, 0
        trace = []
        for seq, pub in enumerate(source,1):
            before = pub['before_ns']
            if pub['sequence'] != seq or not previous <= before <= pub['after_ns']:
                raise ValueError(f'{topic}: invalid publication order at {seq}')
            previous = pub['after_ns']
            when = 'preflight' if before < start_ns else 'autonomy' if before < stop_ns else 'poststop'
            phases[when]['source'] += 1
            event = dict(pub,phase=when)
            trace.append(event)
            # FIFO admission ceases at close, not at T98. CANCELING and
            # CANCELED during the orderly stop must still arrive individually.
            if before >= close_ns:
                phases[when]['outside_closed_epoch'] += 1
                event['outcome'] = 'after_close'
            elif matched < len(rows) and rows[matched]['cdr_sha256'] == pub['cdr_sha256']:
                capture = rows[matched]
                if not before <= capture['monotonic_ns'] <= close_ns:
                    raise ValueError(f'{topic}: capture outside publication or admission epoch')
                matched += 1
                phases[when]['captured'] += 1
                event.update(outcome='captured',capture_sequence=matched,rpc_id=capture['rpc_id'],
                             capture_monotonic_ns=capture['monotonic_ns'],capture_sim_ns=capture['gz_ns'])
            else:
                phases[when]['missing'] += 1
                event['outcome'] = 'missing'
                continuity['errors'].append(f'{topic}: missing {when} status publication {seq}')
        if matched != len(rows):
            continuity['errors'].append(f'{topic}: duplicated, reordered or unknown status capture')
        summary[robot] = dict(phases=phases,matched_in_order=matched,received=len(rows),trace=trace)


def calibration_sources(ready, gateway):
    """Tie each observed R92 transform to the actual D0 input and sealed start."""
    edge = dict(frame_id='merge_map',child_frame_id='map',stamp_ns=0)
    sources = {}
    for row in gateway['topics']['R']['captured']:
        if row['flow'] not in (24,44,64) or not any(e['child_frame_id']=='map' for e in row['tf_edges']):
            continue
        robot = ROBOTS[row['flow']//20-1]
        topic = f'/{robot}/tf_static'
        stamp = row['source_take']['metadata']['source_timestamp']
        if row['source_topic'] != topic or row['tf_edges'] != [edge] or topic in sources or not stamp:
            raise ValueError(f'{topic}: invalid or duplicate static map transform')
        sources[topic] = dict(robot=robot,flow=row['flow'],native_id=row['direct_native_id'],
                              dds_source_ns=stamp)
    if len(sources) != len(ROBOTS):
        raise ValueError('Missing robot static map transform at D0 ingress')
    for row in jsonl(Path(ready['exp02']['observer'])):
        if row['kind'] != 'tf_static':
            continue
        source = sources[row['topic']]
        if row['dds_source_ns'] != source['dds_source_ns']:
            continue  # Other static edges belong to robot_state_publisher.
        x,y,yaw = ready['common_start_xy_yaw'][ROBOTS.index(source['robot'])]
        transform = dict(source_sim_ns=0,frame_id='merge_map',child_frame_id='map',
                         translation=[x,y,0.],rotation=[0.,0.,math.sin(yaw/2.),math.cos(yaw/2.)])
        if row['robot'] != source['robot'] or row['transforms'] != [transform]:
            raise ValueError(f"{row['topic']}: observed static TF differs from sealed start")
        source.update(transform=transform,observer_seq=row['seq'])
        if all('transform' in s for s in sources.values()):
            return sources
    raise ValueError('Missing independent R92 observation of static map calibration')


def check_consumers(case, gateway, attempts, calibration=None):
    """Match each observed HQ uplink take against the measured DDS publish bracket."""
    index = PublicationIndex(gateway['topics']['C']['delivered'])
    pending, inputs, poses, decisions = {}, Counter(), Counter(), []
    controller = case/'controller'
    summary = read(controller/'consumer-trace-summary.json')
    rows = 0
    for rows, row in enumerate(jsonl(controller/'consumer-trace.jsonl'), 1):
        if row['event_id'] != rows:
            raise ValueError('Gap in HQ input trace')
        if row['kind'] == 'hq_native_take':
            topic = row['topic']
            pending[rows] = topic
            if topic not in ('/merge_map','/peer_keepout_state') and not topic.endswith('/'+SHARED):
                match = publication_candidates(row,index.possible(row))
                if len(match['candidates']) != 1:
                    raise ValueError(f'{topic}: no unique gateway publication for HQ take {rows}')
                if calibration and topic in calibration:
                    source = calibration[topic]
                    if match['candidates'][0]['native_id'] == source['native_id']:
                        if 'hq_take' in source:
                            raise ValueError(f'{topic}: duplicate HQ calibration take')
                        source['hq_take'] = rows
        elif row['kind'] == 'hq_input_callback':
            topic = row['topic']
            if not row['original_returned'] or pending.pop(row['take_event_id'],None) != topic:
                raise ValueError(f'{topic}: unverified HQ input callback')
            inputs[topic] += 1
            if calibration and topic in calibration and calibration[topic].get('hq_take') == row['take_event_id']:
                if row['tf_edges'] != [dict(target='merge_map',source='map',stamp_ns=0)]:
                    raise ValueError(f'{topic}: inconsistent HQ static transform')
                calibration[topic]['hq_callback'] = rows
            if row['valid_pose_applied']:
                poses[topic.split('/')[1]] += 1
        elif row['kind'] == 'hq_policy_use' and row['original_returned']:
            decisions.append(row['decision_id'])
    required = {'/merge_map','/peer_keepout_state'}
    if calibration and not all('hq_callback' in s for s in calibration.values()):
        raise ValueError('Missing HQ receipt of robot map calibration')
    required.update(f'/{robot}/{UP[k]}' for robot in ROBOTS for k in (1,2,3,4,5))
    if (pending or summary['rows'] != rows or summary['pending_take_without_callback']
            or not required.issubset(inputs)
            or decisions != list(range(1,attempts+1)) or (attempts and set(poses) != set(ROBOTS))):
        raise ValueError('Incomplete HQ input or decision trace')
    return inputs, poses


def check_actions(gateway, queue, actions, requests):
    missing = [uuid for uuid, action in actions.items() if action.get('accepted') is None]
    if missing:
        raise ValueError(f"Missing HQ acceptance receipt for UUIDs: {', '.join(missing)}")
    calls = list(records(gateway,'tb_t98_action_request'))
    if Counter((e['flow'],e['rpc_id']) for e in calls) != requests:
        raise ValueError('Missing Action request witness')
    rejected = {(r['flow'],r['rpc_id'],r['uuid']) for r in queue['proxy_admission_rejections']}
    sent, queried = Counter(), Counter()
    for call in calls:
        flow, uuid = call['flow'], call['uuid']
        robot = (flow-200)//20
        if uuid not in actions or actions[uuid]['robot'] != f'tb{robot}':
            raise ValueError('Wrong robot or unknown Action UUID')
        if not call['forwarded'] and (flow,call['rpc_id'],uuid) not in rejected:
            raise ValueError('Unexplained proxy rejection')
        if flow%20 == 0:
            sent[uuid] += 1
        elif flow%20 == 2:
            queried[uuid] += 1
    if sent != Counter(actions.keys()) or queried != Counter(u for u,a in actions.items() if a['accepted']):
        raise ValueError('HQ goals or GetResult requests missing from gateway')
    for i, robot in enumerate(ROBOTS, 1):
        guard = gateway['guards'][str(i)]
        replies = {r['uuid']:r['accepted'] for r in guard['actions'] if r['kind']=='actual_local_goal_response'}
        expected = {u:a['accepted'] for u,a in actions.items() if a['robot']==robot}
        for flow, rpc, uuid in rejected:
            if (flow-200)//20 == i and expected.pop(uuid,None) is not False:
                raise ValueError('Rejected proxy request recorded as a Nav2 acceptance')
        if replies != expected or guard['owned_unknown_or_active'] or guard['terminals'].keys() != {
                u for u, accepted in replies.items() if accepted}:
            raise ValueError(f'{robot}: inconsistent Nav2 responses or unresolved ownership')
        for uuid,status in guard['terminals'].items():
            if status not in (4,5,6) or actions[uuid].get('raw_status',status) != status:
                raise ValueError(f'{robot}: conflicting Nav2 terminal state')


def check_navigation(case, actions, stamps, counts, inputs, continuity, with_identity=False):
    journal, plans, feedback, active = [], Counter(), Counter(), Counter()
    markers = defaultdict(list)
    for event in jsonl(case/'controller/allocation-events.jsonl'):
        kind = event['kind']
        if kind in JOURNAL:
            journal.append(event)
        elif kind in ('a0_safety_ack','a0_direct_safety_bound'):
            raise ValueError('Direct safety registry in a gateway run')
        elif kind in ('gateway_hq_inputs','shared_navigation_activation_requested','shared_navigation_map_activated'):
            markers[kind].append(event)
        elif kind == 'exp02_nav2_plan':
            robot = event['robot']
            topic = f'/{robot}/plan'
            if event['source'] != topic or round(event['plan_g']*1e9) not in stamps[topic]:
                raise ValueError(f'{robot}: plan without a matching gateway delivery')
            plans[robot] += 1
        elif kind == 'active_route_guard_snapshot':
            for robot, plan in event['plans'].items():
                if plan['plan_sim_ns'] not in stamps[f'/{robot}/plan'] or actions[plan['uuid']]['robot'] != robot:
                    raise ValueError(f'{robot}: unmatched active route')
                active[robot] += 1
        elif kind == 'feedback':
            feedback[event['robot']] += 1
    if (not journal or journal[0]['kind'] != 'fixed_startup_initialized'
            or read(case/'received-controller-records.json') != journal or counts[95] != len(journal)):
        raise ValueError('Flow 95 supervisor journal differs from HQ ownership records')
    hq, = markers['gateway_hq_inputs']
    topics = {'/merge_map','/peer_keepout_state'}
    topics.update(f'/{r}/{t}' for r in ROBOTS for t in (*UP.values(),SHARED))
    if (hq['domain'] != 91 or hq['topics'] != sorted(topics)
            or hq['actions'] != [f'/{r}/navigate_to_pose' for r in ROBOTS]):
        raise ValueError('Unexpected HQ endpoints')
    succeeded = {a['robot'] for a in actions.values() if a.get('raw_status') == 4}
    requested = markers['shared_navigation_activation_requested']
    activated = markers['shared_navigation_map_activated']
    if len(requested) != int(succeeded == set(ROBOTS)) or len(activated) != len(requested):
        raise ValueError('Inconsistent shared navigation activation')
    activation = requested[0]['activation_sim_ns'] if requested else None
    if requested and activated[0]['activation_sim_ns'] != activation:
        raise ValueError('HQ shared map activation marker changed')
    publications = defaultdict(Counter)
    sources = defaultdict(list)
    received = []
    for row in jsonl(case/'shared-navigation-map-publication.jsonl'):
        if row.get('kind') == 'activation_received':
            received.append(row['activation_sim_ns'])
        elif row['phase'] == 'shared_navigation' and row['map_load_sim_ns'] == activation:
            stamp = map_key(row,round(row['map_stamp']*1e9),with_identity)
            publications[row['topic']][stamp] += 1
            sources[row['topic']].append((phase(round(row['sim']*1e9),continuity['end_sim_ns']),stamp))
        else:
            raise ValueError('Unexpected central shared map publication')
    if received != ([activation] if requested else []):
        raise ValueError('Shared map trigger not received by central merge')
    robots = {}
    continuity['shared_maps'] = {}
    for i, robot in enumerate(ROBOTS,1):
        f, a = i*20, 200+i*20
        topic = f'/{robot}/{SHARED}'
        relayed = Counter()
        relay_stamps = []
        for row in jsonl(case/f'shared-navigation-relay-{robot}.jsonl'):
            shared = row['phase'] == 'shared_navigation'
            if shared:
                stamp = map_key(row,round(row['map_stamp']*1e9),with_identity)
            if (row['robot'] != robot or row['topic'] != f'/{robot}/shared_navigation/map'
                    or row['source'] != (topic if shared else f'/{robot}/map')
                    or (not shared and (row['phase'] != 'own_slam' or relayed['shared_navigation']))
                or (shared and (row['map_load_sim_ns'] != activation or stamp not in stamps[topic]))):
                raise ValueError(f'{robot}: wrong shared navigation map source or activation marker')
            relayed[row['phase']] += 1
            if shared:
                relay_stamps.append(stamp)
        continuity['shared_maps'][robot] = dict(
            gateway=occurrence_check(topic,sources[topic],stamps[topic],continuity['errors']),
            relay=occurrence_check(topic+' relay',sources[topic],relay_stamps,continuity['errors']))
        shared = relayed['shared_navigation']
        if (not relayed['own_slam'] or bool(shared) != bool(requested)
                or not Counter(stamps[topic]) <= publications[topic]
                or shared > counts[f+13] or bool(counts[f+13]) != bool(requested)
                or bool(inputs[topic]) != bool(requested)
                or not all(counts[f+k] for k in (1,2,3,4,5,10,11,12)) or not counts[a+8]
                or plans[robot] > counts[f+14] or feedback[robot] > counts[a+6]
                or (robot in succeeded and (not plans[robot] or not counts[a+7]))):
            raise ValueError(f'{robot}: incomplete navigation delivery')
        robots[robot] = dict(plans_received=plans[robot], active_route_uses=active[robot],
            shared_maps_relayed=shared, feedback_callbacks=feedback[robot],
            uplink_frames={name:counts[f+k] for k,name in UP.items()},
            downlink_frames=dict(masks=counts[f+10], health=counts[f+11],
                                 filter_info=counts[f+12], link_map=counts[f+13]),
            action_frames={str(a+k):counts[a+k] for k in range(9)})
    return robots


def check_ports(case, session, gateway, robots, masks, report, continuity, require_motion=False):
    """Verify physical ROS ports separately from the R92 end of the TCP links."""
    from .ports import ACTION, SERVICES, TO_ROBOT, TO_SIM

    def check_domains(state):
        if (state['session_id'] != session or state['sim_domain'] != 92
                or {r:s['domain'] for r,s in state['robots'].items()} != ROBOT_DOMAINS):
            raise ValueError('Wrong robot port session or domains')
        for robot,data in state['robots'].items():
            if data['graph_issue'] is not None:
                continuity['graph_issues'][robot] = data['graph_issue']

    continuity['graph_issues'] = {}
    continuity['unattributed_port_differences'] = {}
    check_domains(report)
    checks = 0
    for event in jsonl(case/'events.jsonl'):
        if event['kind'] != 'robot_ports_checked':
            continue
        state = event['state']
        check_domains(state)
        for robot, data in state['robots'].items():
            if (not 0 <= event['checked_monotonic_ns'] - state['monotonic_ns'] <= 2_000_000_000
                    or not all(f'/{robot}/{n}' in data['nodes'] for n in
                               ('slam_toolbox','controller_server','planner_server','bt_navigator'))):
                raise ValueError(f'{robot}: stale or incomplete port heartbeat')
        checks += 1
    # The first health check is due immediately, even in a sub-period T98 run.
    if not checks:
        raise ValueError('No robot port heartbeat observed')
    if continuity['graph_issues']:
        continuity['errors'].append('Robot port graph violation')

    for i,robot in enumerate(ROBOTS,1):
        prefix = f'/{robot}/'
        port = report['robots'][robot]
        for key, names in [('to_robot',TO_ROBOT),('to_sim',TO_SIM),('requests',SERVICES)]:
            allowed = {k if k == '/clock' else prefix+k for k in names}
            if set(port[key]) != allowed or any(type(v) is not int or v < 0 for v in port[key].values()):
                raise ValueError(f'{robot}: wrong {key} endpoints')
        req, down, up = port['requests'], port['to_robot'], port['to_sim']
        row = robots[robot]
        # Compare counts only in the causal direction. Odom and odom TF
        # originate in Gazebo, so their R92 counts are not robot publications.
        if (req != port['responses'] or not all(req[prefix+s] for s in SERVICES if not s.startswith(ACTION))
                or not all(n for k,n in down.items() if k != prefix+SHARED)
                or down[prefix+'peer_keepout_mask'] > masks[robot]
                or down[prefix+'peer_keepout_filter_info'] > row['downlink_frames']['filter_info']
                or not row['shared_maps_relayed'] <= down[prefix+SHARED] <= row['downlink_frames']['link_map']
                or not up[prefix+'shared_navigation/map']
                or any(up[prefix+k] < row['uplink_frames'][k] for k in ('map','tf_static','plan','local_costmap/costmap'))
                or any(up[prefix+ACTION+k] < row['action_frames'][str(200+20*i+offset)]
                       for offset,k in ((6,'feedback'),(7,'status')))):
            raise ValueError(f'{robot}: incomplete robot port delivery or service response')

        # Guard and supervisor can request additional cleanup or CancelAll.
        calls = port['action_calls']
        if require_motion:
            motion = port.get('motion')
            if not motion or motion['revision'] != REVISION:
                raise ValueError(f'{robot}: missing robot motion interlock')
            if motion['fault']:
                continuity['errors'].append(f'{robot}: motion interlock fault: {motion["fault"]}')
            if any(c.get('port_refusal') for c in calls):
                continuity['errors'].append(f'{robot}: goal refused by motion interlock before Nav2')
            if motion['blocked'] + motion['forwarded'] != up[prefix+'cmd_vel']:
                raise ValueError(f'{robot}: incomplete velocity gate evidence')
        if Counter(c['service'] for c in calls) != Counter({k:v for k,v in req.items() if k.startswith(prefix+ACTION)}):
            raise ValueError(f'{robot}: missing Action response witness')
        guard = gateway['guards'][str(i)]
        replies = Counter((c['uuid'],c['accepted']) for c in calls if c['service'] == prefix+ACTION+'send_goal')
        if replies != Counter((a['uuid'],a['accepted']) for a in guard['actions'] if a['kind']=='actual_local_goal_response'):
            raise ValueError(f'{robot}: robot-side SendGoal reply mismatch')
        for offset,kind in [(0,'send_goal'),(2,'get_result'),(4,'cancel_goal')]:
            sent = Counter(r['uuid'] for r in records(gateway,'tb_t98_action_request')
                           if r['forwarded'] and r['flow']==200+20*i+offset)
            received = Counter(c['uuid'] for c in calls if c['service']==prefix+ACTION+kind
                               and (offset != 2 or guard['terminals'].get(c['uuid']) == c['status']))
            if not sent <= received:
                raise ValueError(f'{robot}: {kind} missing its actual robot reply')
        # No per-frame source time for these lanes. Preserve differences
        # without inventing either their phase or a packet loss rate.
        untraced = [('local_costmap/costmap',row['uplink_frames']['local_costmap/costmap']),
                    ('plan',row['uplink_frames']['plan'])]
        if 'action_status' not in continuity:
            untraced.append((ACTION+'status',row['action_frames'][str(207+20*i)]))
        for key,n in untraced:
            if up[prefix+key] != n:
                continuity['unattributed_port_differences'][prefix+key] = up[prefix+key]-n
                continuity['errors'].append(f'{prefix+key}: unlocated port to gateway count difference')
        if down[prefix+'peer_keepout_filter_info'] != row['downlink_frames']['filter_info']:
            continuity['errors'].append(f'{robot}: filter info not forwarded')
        row['ports'] = {k:v for k,v in port.items() if k not in ('mask_cdr_sha256',
            'mask_publish_monotonic_ns','mask_publish_sim_ns','feedback_publications','status_publications')}
    return checks


def check_gateway(case, ready, actions, proof):
    from .protocol import HEADER
    from .transport_qos import MASK, FEEDBACK, STATUS
    net = ready['network']
    safe = motion_period_ns(ready['tb_t98']) is not None
    status_history = ready['tb_t98'].get('hq_revision') == HQ_REVISION
    session = net['session_id']
    boot = read(case/'exp02-hq-bootstrap.json')
    if (boot['domain'] != 91 or boot['transport'] != TRANSPORT
            or boot['business_config'] != '/mnt/'+ready['tb_t98']['business_config']):
        raise ValueError('Unexpected D0 HQ bootstrap')
    network = case.with_name(case.name+'.network')
    hub = read(network/'result.json')
    native = read(network/'native/native-summary.json')
    if (hub['ingress_messages'],hub['delivered_messages'],native['completed_messages']) != (0,0,0):
        raise ValueError('Unexpected ns-3 business traffic in D0')
    gateway = read(case/'network-gateway.json')
    check_tcp(gateway)
    saved = read(case/'network-gateway-saved.json')
    installed, = records(gateway,'tb_t98_routes_installed')
    proxy, = records(gateway,'ros_delay_proxy_entry')
    production, = records(gateway,'common_raw_destination_production_entry')
    graph = list(records(gateway,'tb_t98_graph_checked'))
    if (not saved['saved'] or saved['records'] != len(gateway['records'])
            or installed['transport'] != TRANSPORT or installed['routes'] != {str(k):list(v) for k,v in ROUTES.items()}
            or installed.get('motion_revision') != ready['tb_t98'].get('motion_revision')
            or installed.get('hq_revision') != ready['tb_t98'].get('hq_revision')
            or (status_history and installed.get('status_depth') != STATUS.depth)
            or (installed['central_domain'], installed['robot_domain']) != (91,92)
            or (installed['mask_depth'],installed['feedback_depth']) != (MASK.depth,FEEDBACK.depth)
            or proxy['delay_ns'] != 0 or proxy['business_backend'] != 'ROS_LOCAL_WALL_DELAY_FIFO'
            or production['direct_reference'] is not False or production['execution_profile'] != net['execution_profile']
            or not graph or any(r['issue'] is not None for r in graph)):
        raise ValueError('Missing D0 gateway, domain or graph evidence')
    fresh = post_case.freshness_application_proof(ready, dict(physical_path='A1'),
        dict(proof['source_freshness_actual_non_gateway'],Gateway=[production['source_freshness_applied']]),
        set(proof['source_freshness_known_owned_pids']), proof['source_freshness_owned_roles'],
        proof['controller_not_started_proven'])
    if not fresh['pass_']:
        raise ValueError(f"Freshness policy not applied: {fresh['errors']}")
    queue = read(case/'ros-delay-queue.json')
    counts, sizes, requests = check_fifo(gateway,queue,session)
    stamps = check_topics(gateway,queue,case,safe)
    continuity = dict(end_sim_ns=round(proof['actual_window']['end']*1e9),errors=[],
        scope='Preflight before G20, autonomy [20,end), poststop from end. Full-run matches by source '
              'phase. Poststop tails are reported separately. DDS takes are observed cohorts. '
              'Equal ordered CDR occurrences do not prove unique generation or application use.')
    report = read(case/'robot-ports.json')
    masks = check_masks(case,gateway,queue,session,report['robots'],continuity)
    check_uplinks(case,gateway,queue['close']['begin_monotonic_ns'],continuity)
    check_feedback(gateway,report['robots'],continuity)
    if status_history:
        check_status(gateway,report['robots'],continuity,read(case/'t98-online.json')['bound_monotonic_ns'],
                     queue['close']['begin_monotonic_ns'])
    check_actions(gateway,queue,actions,requests)
    if ready['tb_t98'].get('static_tf') == STATIC_TF:
        continuity['static_tf'] = calibration_sources(ready,gateway)
    inputs, poses = check_consumers(case,gateway,proof['actual_attempt_count'],continuity.get('static_tf'))
    robots = check_navigation(case,actions,stamps,counts,inputs,continuity,safe)
    heartbeats = check_ports(case,session,gateway,robots,masks,report,continuity,safe)
    return dict(transport=TRANSPORT, central_domain=91, sim_domain=92, robot_domains=ROBOT_DOMAINS,
        graph_checks=len(graph), robot_ports_checks=heartbeats, mask_depth=installed['mask_depth'],
        feedback_depth=installed['feedback_depth'],
        ns3_business_messages=0, frames_by_flow=counts, payload_bytes_by_flow=sizes,
        mr3_bytes_by_flow={f:sizes[f] + HEADER.size*n for f,n in counts.items()},
        robots=robots, hq_callbacks=inputs, valid_poses=poses, accepted_masks=masks, continuity=continuity,
        scope='Whole-run FIFO admissions to actual destinations. HQ uplink DDS publish brackets are '
              'observed candidates, not writer identity. Graph checks are sampled. 89/95 are supervision only.')
