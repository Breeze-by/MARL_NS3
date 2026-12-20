"""Offline checks of stop qualification, the actual decision prefix and first hits."""
from collections import Counter, defaultdict
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.tb_t98 import audit, gateway_audit


def evidence(end=38., reason=audit.EARLY):
    result = dict(end_reason=reason, preflight=True, smoke_started=True, run_integrity=True,
                  observed_stop=True, lifecycle_pause_healthy=True, error=None, hazard=None,
                  autonomy_start_sim=20., sim_elapsed=end-20.)
    host = dict(runner_exit=0, hub_exit=0)
    network = dict(network_run_integrity=True)
    full = reason == audit.BUDGET
    journal = [dict(state='HOST_EXITED', returncode=0),
               dict(state='QUALIFIED_WINDOW' if full else 'STOPPED_WITH_CLOSURE',host_returncode=0)]
    slots = [dict(planned_sim_ns=t*audit.NS, actual_sim_ns=t*audit.NS)
             for t in range(25,140,5) if t < end]
    proof = dict(original_run_stop_network_qualification=full, original_run_integrity=True,
                 original_end_reason=reason, original_run_error=None, original_hazard=None,
                 original_gateway_failure=None, observer_error_events=[],
                 engineering_checks=dict.fromkeys(audit.run.run_batch.ENGINEERING_GATES,True),
                 actual_window=dict(start=20.,end=end,duration=end-20.),
                 actual_attempt_count=len(slots),
                 decision_boundary_barrier=dict(pass_=True,errors=[],matched=slots))
    return proof, journal, result, host, network


def ab_pair(end, reason, threshold):
    hit = dict(seq=10,cdr_file='000010.cdr',capture_node_sim_ns=end*audit.NS,
               elapsed_sim_s=end-20.,coverage=threshold)
    measured = dict(T95_s=end-20., t95=hit, T98_s=None, t98=None, samples=11,
                    quality_valid_samples=8,status='not_reached_within_budget')
    if threshold >= .98:
        measured.update(T98_s=end-20.,t98=hit,status='reached')
    online = dict(deepcopy(measured),session_id=77,start_sim_ns=20*audit.NS,
                  end_reason=reason,bound_sim_ns=end*audit.NS,bound_monotonic_ns=250,
                  t98_available_monotonic_ns=249 if reason==audit.EARLY else 251)
    return online, measured, 77, end*audit.NS, reason


class AuditTests(unittest.TestCase):
    def test_mask_continuity_affects_qualification_without_counting_unready_or_tail(self):
        source, frames, arrivals, records, ports = [], [], [], [], {}
        states = [dict(sequence=i,generated_sim=g,ready=i>1,
                       odom_stamps=dict.fromkeys(gateway_audit.ROBOTS,g),
                       correction_stamps=dict.fromkeys(gateway_audit.ROBOTS,g))
                  for i,g in enumerate([1,9,20,29,30],1)]
        health = []
        for i,r in enumerate(gateway_audit.ROBOTS,1):
            ports[r] = dict(to_robot={f'/{r}/peer_keepout_mask':3},
                mask_cdr_sha256=['m2','m3','m4'],mask_publish_monotonic_ns=[4,5,6],
                mask_publish_sim_ns=[9*audit.NS,20*audit.NS,29*audit.NS])
            for state in states:
                seq = state['sequence']
                source.append(dict(session_id=7,robot=r,bound_state=state,mask_cdr_sha256=f'm{seq}',
                                   health_cdr_sha256=f'h{seq}'))
                if seq == 5:
                    continue  # Source published exactly at the stop boundary.
                health.append(dict(flow=i*20+11,endpoint_capture_monotonic_ns=1,cdr_sha256=f'h{seq}'))
                n = len(frames)+1
                frame = dict(sequence=n,flow=20*i+10,receiver=i)
                frames.append(frame)
                records.append(dict(kind='tb_t98_mask_ingress',native_id=n,robot=r,sequence=seq,
                                    mask_cdr_sha256=f'm{seq}'))
                arrivals.append(dict(native=dict(frame,native_id=n),binding=source[-1],
                                     accepted=state['ready'],accept_bound_after_monotonic_ns=seq))
        saved = dict(saved=True,rows=5,last_sequence=5,mask_records=15,pending_undelimited_masks=0)
        gateway = dict(topics={'C':dict(captured=health)},records=records,bound_masks=arrivals)
        queue = dict(frames=frames,close=dict(begin_monotonic_ns=100))
        def check():
            co = dict(end_sim_ns=30*audit.NS,errors=[])
            with patch.object(gateway_audit,'read',return_value=saved), \
                    patch.object(gateway_audit,'jsonl',side_effect=[states,source]):
                gateway_audit.check_masks(Path(),gateway,queue,7,ports,co)
            return co, audit.qualifies(dict(gateway=dict(continuity=co)),False,'reached')
        co, valid = check()
        self.assertTrue(valid,co['errors'])
        self.assertEqual(co['masks']['tb3']['startup_not_ready_rejections'],[1])
        self.assertEqual(co['masks']['tb3']['missing_gateway']['poststop'],[5])
        port = ports['tb3']
        for bad in (dict(mask_cdr_sha256=[],mask_publish_monotonic_ns=[],mask_publish_sim_ns=[],
                         to_robot={'/tb3/peer_keepout_mask':0}),
                    dict(mask_cdr_sha256=['m2','m2','m4']), dict(mask_publish_sim_ns=[None,0,0]),
                    dict(mask_publish_sim_ns=[9*audit.NS,21*audit.NS,29*audit.NS])):
            with patch.dict(port,bad):
                self.assertFalse(check()[1])
        # Remove the entire trace for an admitted interval, not just its destination.
        for rows in (arrivals,records,frames):
            del rows[-2]
        for key in ('mask_cdr_sha256','mask_publish_sim_ns','mask_publish_monotonic_ns'):
            del port[key][1]
        port['to_robot']['/tb3/peer_keepout_mask'] = 2
        co, valid = check()
        self.assertFalse(valid)
        self.assertEqual(co['masks']['tb3']['missing_gateway']['autonomy'],[3])

    def test_feedback_occurrences_are_matched_before_phase_filtering(self):
        errors = []
        sources = [('autonomy','same'),('autonomy','same'),('poststop','tail')]
        result = gateway_audit.occurrence_check('feedback',sources,['same','same'],errors)
        self.assertFalse(errors)
        self.assertEqual(result['phases']['poststop']['unmatched'],1)
        gateway_audit.occurrence_check('feedback',sources,['same','tail'],errors)
        self.assertTrue(errors)

    def test_status_occurrence_order_and_stop_boundary(self):
        from .transport_qos import STATUS
        topic = '/tb1/navigate_to_pose/_action/status'
        ports = {r:dict(to_sim={f'/{r}/navigate_to_pose/_action/status':0},
                        status_depth=STATUS.depth,status_publications=[]) for r in gateway_audit.ROBOTS}
        # Two same-tick updates after the stop request must still reach the
        # gateway. Only publications after FIFO closure are outside its scope.
        data = [(19,'old'),(25,'goal'),(30,'canceling'),(31,'canceled'),(41,'tail')]
        ports['tb1']['to_sim'][topic] = len(data)
        ports['tb1']['status_publications'] = [dict(sequence=i,before_ns=t,after_ns=t+1,cdr_sha256=d)
                                              for i,(t,d) in enumerate(data,1)]
        clock = dict(kind='actual_R_clock_relayed_C',gazebo_ns=20_000_000_000,
                     R_callback_capture_monotonic_ns=20)
        arrivals = [dict(kind='action_CDR_capture',sender=1,flow=227,rpc_id=i,gz_ns=t,
                         monotonic_ns=t+1,cdr_sha256=d) for i,(t,d) in enumerate(data[:-1],1)]
        def check(rows):
            result = dict(errors=[])
            gateway_audit.check_status(dict(records=[clock,*rows]),ports,result,30,40)
            return result['action_status']['tb1'],result['errors']
        status, errors = check(arrivals)
        self.assertFalse(errors)
        self.assertEqual(status['phases']['poststop'],dict(source=3,captured=2,outside_closed_epoch=1))
        for i, phase in enumerate(('preflight','autonomy','poststop','poststop')):
            status, errors = check(arrivals[:i]+arrivals[i+1:])
            self.assertIn(f'missing {phase} status publication {i+1}',errors[0])
            self.assertEqual(status['trace'][i]['outcome'],'missing')
        self.assertTrue(check(arrivals+[arrivals[-1]])[1])
        self.assertTrue(check(arrivals[:-1]+[arrivals[-2]])[1])
        self.assertTrue(check([*arrivals[:2],arrivals[3],arrivals[2]])[1])
        with self.assertRaises(ValueError):
            check([dict(arrivals[0],monotonic_ns=17),*arrivals[1:]])

    def test_launch_crashes_are_distinct_from_normal_sigint(self):
        with TemporaryDirectory() as tmp:
            log = Path(tmp)/'launch.log'
            log.write_text(
                "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n"
                "[ERROR] [python3-6]: process has died [pid 8, exit code -2, cmd 'python3 -B /mnt/net01/bound_peer.py'].\n"
                "[ERROR] [python3-20]: process has died [pid 9, exit code -11, cmd '/usr/bin/python3 -B /mnt/tools/tb_t98/endpoint.py tb1 /bin/multirobot_slam_toolbox_node --ros-args'].\n"
                "[ERROR] [python3-35]: process has died [pid 10, exit code -6, cmd '/usr/bin/python3 -B /mnt/tools/tb_t98/endpoint.py tb3 /bin/robot_state_publisher --ros-args'].\n")
            failures = audit.launch_child_failures(log)
            self.assertEqual([(r['line'],r['pid'],r['signal'],r['endpoint'],r['executable']) for r in failures],
                [(3,9,'SIGSEGV','tb1','multirobot_slam_toolbox_node'),
                 (4,10,'SIGABRT','tb3','robot_state_publisher')])
            self.assertTrue(all(r['during_shutdown'] for r in failures))

    def test_fifo_requires_real_destination_and_allowed_route(self):
        from .protocol import HEADER
        tcp = dict(tcp_channel=1, tcp_sequence=1, tcp_bytes=HEADER.size+32)
        frame = dict(sequence=1, sender=1, receiver=0, flow=21, rpc_id=0, bytes=32,
                     capture_monotonic_ns=11, due_monotonic_ns=11, release_monotonic_ns=14,
                     tcp_sent_monotonic_ns=12, tcp_received_monotonic_ns=13, **tcp)
        queue = dict(schema='ros-local-wall-delay-fifo-v1', delay_ns=0,
                     close=dict(admitted_frames_pending=0), frames=[frame])
        meta = dict(sender=1, receiver=0, flow=21, native_id=1, bytes=40,
                    backend='ROS_LOCAL_WALL_DELAY_FIFO', endpoint_capture_monotonic_ns=10,
                    endpoint_receive_monotonic_ns=15, session_id=7, **tcp)
        received = dict(kind='destination_complete_message', meta=meta, rpc_id=0, cdr_bytes=32, monotonic_ns=16)
        gateway = dict(mode='A', failure=None, hub_deliveries=[], records=[received])
        counts, sizes, _ = gateway_audit.check_fifo(gateway,queue,7)
        self.assertEqual((counts[21],sizes[21]),(1,32))
        with self.assertRaises(ValueError):
            gateway_audit.check_fifo(dict(gateway,records=[]),queue,7)
        for invalid in (dict(receiver=2), dict(flow=26), dict(due_monotonic_ns=12),
                        dict(tcp_sent_monotonic_ns=9), dict(tcp_received_monotonic_ns=11),
                        dict(tcp_received_monotonic_ns=15), dict(release_monotonic_ns=16)):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                gateway_audit.check_fifo(gateway,dict(queue,frames=[dict(frame,**invalid)]),7)
        for invalid in (dict(tcp_channel=2), dict(tcp_sequence=2), dict(tcp_bytes=32), dict(session_id=8)):
            bad = dict(received, meta=dict(meta, **invalid))
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                gateway_audit.check_fifo(dict(gateway,records=[bad]),dict(queue,frames=[dict(frame,**invalid)]),7)

    def test_fifo_needs_four_tcp_connections(self):
        links = [dict(channel=i,central_port=4000+i,peer_port=5000+i) for i in range(4)]
        gateway = dict(records=[dict(kind='tb_t98_tcp_connected', schema='MR3/1', links=links)])
        gateway_audit.check_tcp(gateway)
        links[1].update(central_port=4000, peer_port=5000)
        with self.assertRaises(ValueError):
            gateway_audit.check_tcp(gateway)

    def test_gateway_action_requires_same_robot_and_closed_uuid(self):
        calls = [dict(kind='tb_t98_action_request', flow=f, rpc_id=f, uuid='goal', forwarded=True)
                 for f in (220,222)]
        guards = {str(i):dict(actions=[], terminals={}, owned_unknown_or_active=[]) for i in (1,2,3)}
        guards['1'].update(actions=[dict(kind='actual_local_goal_response',uuid='goal',accepted=True)],
                           terminals={'goal':5})
        gateway = dict(records=calls,guards=guards)
        queue = dict(proxy_admission_rejections=[])
        actions = dict(goal=dict(robot='tb1', accepted=True))
        requests = Counter([(220,220),(222,222)])
        # An in-flight goal can close at the robot after HQ has stopped spinning.
        gateway_audit.check_actions(gateway,queue,actions,requests)
        with self.assertRaisesRegex(ValueError, 'Missing HQ acceptance receipt.*goal'):
            gateway_audit.check_actions(gateway,queue,dict(goal=dict(robot='tb1')),requests)
        guards['1']['terminals'].clear()
        with self.assertRaises(ValueError):
            gateway_audit.check_actions(gateway,queue,actions,requests)
        guards['1']['terminals']['goal'] = 5
        actions['goal']['robot'] = 'tb2'
        with self.assertRaises(ValueError):
            gateway_audit.check_actions(gateway,queue,actions,requests)

    def test_flow95_cannot_hide_a_missing_supervisor_receipt(self):
        start = dict(kind='fixed_startup_initialized')
        request = dict(kind='rl_actual_nav2_goal_request', request_uuid='goal')
        with patch.object(gateway_audit,'jsonl',return_value=[start,request]), \
                patch.object(gateway_audit,'read',return_value=[start]):
            with self.assertRaisesRegex(ValueError,'Flow 95'):
                gateway_audit.check_navigation(Path(),{},{},{95:2},{},{})

    def test_shared_map_only_after_activation_and_from_its_own_link(self):
        robots = gateway_audit.ROBOTS
        topics = ['/merge_map', '/peer_keepout_state']
        topics.extend(f'/{r}/{s}' for r in robots for s in (*gateway_audit.UP.values(),gateway_audit.SHARED))
        start = dict(kind='fixed_startup_initialized')
        hq = [start, dict(kind='gateway_hq_inputs', domain=91, topics=sorted(topics),
                          actions=[f'/{r}/navigate_to_pose' for r in robots])]
        relay = [dict(robot=r, phase='own_slam', topic=f'/{r}/shared_navigation/map',
                      source=f'/{r}/map') for r in robots]
        source = []
        logs = {'allocation-events.jsonl':hq, 'shared-navigation-map-publication.jsonl':source}
        counts = Counter({flow:1 for flow in gateway_audit.ROUTES if flow%20 != 13})
        stamps, inputs, actions = defaultdict(list), Counter(), {}
        def check(with_identity=False):
            for r in robots:
                logs[f'shared-navigation-relay-{r}.jsonl'] = [x for x in relay if x['robot']==r]
            with patch.object(gateway_audit, 'jsonl', side_effect=lambda p: logs[p.name]), \
                    patch.object(gateway_audit, 'read', return_value=[start]):
                continuity = dict(end_sim_ns=27*audit.NS,errors=[])
                result = gateway_audit.check_navigation(Path(),actions,stamps,counts,inputs,
                                                        continuity,with_identity)
                if continuity['errors']:
                    raise ValueError(continuity['errors'])
                return result
        self.assertEqual(check()['tb1']['shared_maps_relayed'],0)
        hq.extend(dict(kind=k,activation_sim_ns=26_000_000_000) for k in
                  ('shared_navigation_activation_requested','shared_navigation_map_activated'))
        source.append(dict(kind='activation_received',activation_sim_ns=26_000_000_000))
        for i, robot in enumerate(robots,1):
            actions[robot] = dict(robot=robot,raw_status=4)
            plan = f'/{robot}/plan'
            hq.append(dict(kind='exp02_nav2_plan',robot=robot,source=plan,plan_g=25))
            stamps[plan].append(25_000_000_000)
            topic = f'/{robot}/shared_navigation/link_map'
            counts[20*i+13] = inputs[topic] = 1
            stamps[topic].append(26_000_000_000)
            grid = dict(phase='shared_navigation',sim=26,map_stamp=26,map_load_sim_ns=26_000_000_000)
            relay.append(dict(grid,robot=robot,source=topic,topic=f'/{robot}/shared_navigation/map'))
            source.extend([dict(grid,topic=topic),dict(grid,topic=topic,sim=27,map_stamp=27)])
        self.assertEqual(check()['tb3']['shared_maps_relayed'],1)
        relay[-1]['source'] = '/tb1/shared_navigation/link_map'
        with self.assertRaises(ValueError):
            check()
        relay[-1]['source'] = '/tb3/shared_navigation/link_map'
        source[-2]['topic'] = '/tb1/shared_navigation/link_map'
        with self.assertRaises(ValueError):
            check()
        source[-2]['topic'] = '/tb3/shared_navigation/link_map'
        # A shared map stamp identifies only the oldest contributing SLAM grid.
        from nav_msgs.msg import OccupancyGrid
        from rclpy.serialization import serialize_message, deserialize_message
        from tools.tb_t98.map_identity import grid_identity
        grid = OccupancyGrid()
        grid.info.width = grid.info.height = 1
        grid.header.stamp.sec = 26
        grid.data = [0]
        first = grid_identity(grid)
        grid.data = [100]
        second = grid_identity(deserialize_message(serialize_message(grid),OccupancyGrid))
        self.assertNotEqual(first,second)
        for row in source[1:]:
            row['grid_identity'] = first
        for row in relay[3:]:
            row['grid_identity'] = first
            stamps[row['source']][:] = [(26_000_000_000, first)]
        source.insert(-1,dict(source[-2],grid_identity=second))
        relay.append(dict(relay[-1],grid_identity=second))
        stamps[relay[-1]['source']].append((26_000_000_000,second))
        counts[73] = 2
        self.assertEqual(check(True)['tb3']['shared_maps_relayed'],2)
        relay[-2:] = reversed(relay[-2:])
        with self.assertRaises(ValueError):
            check(True)
        relay[-2]['grid_identity'] = first
        with self.assertRaises(ValueError):
            check(True)

    def test_port_domains_heartbeat_and_backend_responses(self):
        from .ports import TO_ROBOT, TO_SIM, SERVICES, ACTION
        from .transport import ROBOT_DOMAINS
        report = dict(session_id=7,sim_domain=92,robots={})
        robots, masks = {}, {}
        gateway = dict(records=[],guards={})
        for i,(r,d) in enumerate(ROBOT_DOMAINS.items(),1):
            prefix = f'/{r}/'
            down = {k if k=='/clock' else prefix+k:1 for k in TO_ROBOT}
            down[prefix+gateway_audit.SHARED] = 0
            requests = {prefix+k:int(not k.startswith(ACTION)) for k in SERVICES}
            report['robots'][r] = dict(domain=d,graph_issue=None,to_robot=down,to_sim={prefix+k:3 for k in TO_SIM},
                requests=requests,responses=requests.copy(),action_calls=[],
                nodes=[prefix+n for n in ('slam_toolbox','planner_server','controller_server','bt_navigator')])
            robots[r] = dict(shared_maps_relayed=0,downlink_frames=dict(filter_info=1,link_map=0),
                             uplink_frames={k:2 for k in gateway_audit.UP.values()},action_frames=Counter())
            masks[r] = 2
            gateway['guards'][str(i)] = dict(actions=[],terminals={})
        port = report['robots']['tb1']
        guard = gateway['guards']['1']
        guard['actions'].append(dict(kind='actual_local_goal_response',uuid='goal',accepted=True))
        guard['terminals']['goal'] = 4
        for flow,service,reply in [(220,'send_goal',dict(accepted=True)),(222,'get_result',dict(status=4))]:
            gateway['records'].append(dict(kind='tb_t98_action_request',flow=flow,uuid='goal',forwarded=True))
            topic = '/tb1/'+ACTION+service
            port['requests'][topic] = port['responses'][topic] = 1
            port['action_calls'].append(dict(service=topic,uuid='goal',**reply))
        beat = dict(kind='robot_ports_checked',state=dict(report,monotonic_ns=10),checked_monotonic_ns=15)
        continuity = dict(errors=[])
        def check():
            with patch.object(gateway_audit,'jsonl',return_value=[beat]):
                return gateway_audit.check_ports(Path(),7,gateway,robots,masks,report,continuity)
        self.assertEqual(check(),1)
        with patch.dict(port,graph_issue='foreign robot input'):
            check()
            self.assertEqual(continuity['graph_issues'],{'tb1':'foreign robot input'})
        for obj,key,bad in [(port,'domain',94),(port,'nodes',[]),(report,'session_id',8),
                            (beat,'checked_monotonic_ns',3_000_000_000),
                            (port['action_calls'][1],'status',5),(port['action_calls'][0],'uuid','other'),
                            (port['to_robot'],'/tb1/peer_keepout_mask',0),
                            (port['to_robot'],'/tb2/scan',1)]:
            with self.subTest(key=key),patch.dict(obj,{key:bad}),self.assertRaises(ValueError):
                check()

    def test_ready_json_path_strings(self):
        with TemporaryDirectory() as directory:
            task = Path(directory)
            case = task/'b1f1a2'
            scene, order = task/'scene.json', task/'order.json'
            ready = dict(tb_t98=dict(id='central-quality-t98-v1'), scene_relative_phase=str(scene),
                         exp02=dict(workorder=str(order)))
            audit.save(task/'ready'/f'{case.name}.json',ready)
            audit.save(scene,dict(id='b'))
            audit.save(order,dict(mode='exploration',window_g=[20,140]))
            # Stop at scene validation, before driver, ROS or CDR access.
            with patch.object(audit.original,'scene_inputs',side_effect=StopIteration) as check:
                with self.assertRaises(StopIteration):
                    audit.evaluate(case,{})
                check.assert_called_once_with(dict(id='b'),ready)
            observed = task/f'analysis-{case.name}'/'observed-window.json'
            with patch.object(audit.physical,'load_case',side_effect=StopIteration):
                with self.assertRaises(StopIteration):
                    audit.physical_audit(case,ready,dict(start=20,end=58.35))
            self.assertEqual(audit.read(observed)['window_g'],[20,58.35])
            self.assertEqual(audit.read(order)['window_g'],[20,140])

    def test_preserve_original_proof_and_require_clean_exit(self):
        for args in (evidence(), evidence(140.,audit.BUDGET)):
            before = deepcopy(args)
            audit.validate_exit(*args)
            self.assertEqual(before,args)
        for key in audit.run.run_batch.ENGINEERING_GATES:
            args = evidence()
            args[0]['engineering_checks'][key] = False
            with self.subTest(gate=key), self.assertRaises(ValueError):
                audit.validate_exit(*args)
        for which,key,bad in ((0,'original_hazard','collision'),(2,'error','timeout'),
                              (2,'end_reason','decision_budget'),(2,'observed_stop',False),
                              (3,'runner_exit',1),(4,'network_run_integrity',False)):
            args = evidence()
            args[which][key] = bad
            with self.subTest(field=key), self.assertRaises(ValueError):
                audit.validate_exit(*args)
        args = evidence()
        args[1][0]['returncode'] = 1
        with self.assertRaises(ValueError):
            audit.validate_exit(*args)
        with self.assertRaises(ValueError):
            audit.validate_exit(*evidence(119.,audit.BUDGET))

    def test_decision_prefix_includes_only_ran_slots(self):
        self.assertEqual(audit.decision_prefix(evidence(22.)[0]),[])
        self.assertEqual(len(audit.decision_prefix(evidence(140.,audit.BUDGET)[0])),23)
        proof = evidence(35.)[0]
        self.assertEqual(audit.decision_prefix(proof),[25*audit.NS,30*audit.NS])
        slots = proof['decision_boundary_barrier']['matched']
        proof['actual_attempt_count'] += 1
        slots.append(dict(planned_sim_ns=35*audit.NS,actual_sim_ns=35*audit.NS))
        self.assertEqual(len(audit.decision_prefix(proof)),3)
        slots[1]['actual_sim_ns'] += 1
        with self.assertRaises(ValueError):
            audit.decision_prefix(proof)
        slots.pop(1)
        proof['actual_attempt_count'] -= 1
        with self.assertRaises(ValueError):
            audit.decision_prefix(proof)

    def test_two_second_prefix_and_boundary(self):
        proof = evidence(140.,audit.BUDGET)[0]
        slots = proof['decision_boundary_barrier']['matched']
        slots[:] = [dict(planned_sim_ns=t*audit.NS,actual_sim_ns=t*audit.NS) for t in range(22,140,2)]
        proof['actual_attempt_count'] = len(slots)
        self.assertEqual(len(audit.decision_prefix(proof, 2)),59)
        with self.assertRaises(ValueError):
            audit.decision_prefix(proof, 5)
        proof['actual_window']['end'] = 26
        del slots[2:]
        proof['actual_attempt_count'] = 2
        self.assertEqual(audit.decision_prefix(proof, 2),[22*audit.NS,24*audit.NS])

    def test_milestone_only_cannot_stop(self):
        with self.assertRaises(ValueError):
            audit.check_thresholds(*ab_pair(36,audit.EARLY,.95))
        self.assertIsNone(audit.check_thresholds(*ab_pair(140,audit.BUDGET,.97))['T98_s'])
        self.assertEqual(audit.check_thresholds(*ab_pair(140,audit.BUDGET,.98))['T98_s'],120.)
        self.assertEqual(audit.check_thresholds(*ab_pair(36,audit.EARLY,.99))['T98_s'],16.)

    def test_hit_must_match_actual_online_witness(self):
        for field,bad in (('session_id',78),('bound_sim_ns',99),('t95',None),
                          ('t98',None),('T98_s',1.),('t98_available_monotonic_ns',252)):
            args = ab_pair(36,audit.EARLY,.98)
            args[0][field] = bad
            with self.subTest(field=field), self.assertRaises(ValueError):
                audit.check_thresholds(*args)
        args = ab_pair(36,audit.EARLY,.99)
        args[0]['t98']['seq'] += 1
        with self.assertRaises(ValueError):
            audit.check_thresholds(*args)

    def test_unaligned_contact_and_stop_boundary(self):
        report = dict(qualification=dict(monitored_contact_coverage=False),
                      contact=dict(model_event_counts={}),
                      native_contact=dict(eligible_for_native_stream_comparison=False,
                                          observed_non_ground_episodes=0,witness=dict(packets=0)))
        pair = dict(collision1_name='tb1::body',collision2_name='wall')
        records = [dict(kind='contacts',source_sim_ns=t*audit.NS,states=[pair]) for t in (26,30)]
        with TemporaryDirectory() as directory:
            path = Path(directory)/'observer.jsonl'
            path.write_text(''.join(json.dumps(row,separators=(',',':'))+'\n' for row in records))
            contact,raw,positive = audit.contact_evidence(report,path,26*audit.NS)
            self.assertEqual(raw,1)
            self.assertTrue(positive)
            self.assertIsNone(contact['native'])
            self.assertFalse(audit.contact_evidence(report,path,25*audit.NS)[2])
            report['native_contact']['observed_non_ground_episodes'] = 1
            self.assertTrue(audit.contact_evidence(report,path,25*audit.NS)[2])


if __name__ == '__main__':
    unittest.main()
