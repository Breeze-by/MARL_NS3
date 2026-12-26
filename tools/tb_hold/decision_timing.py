"""Offline Waffle first-order effects of presenting an older C91 fused map.

From the physical project root run /usr/bin/python3 -B -m tools.tb_hold.decision_timing
The host extracts only archived inputs to temporary storage. The ROS Python
interpreter decodes messages but starts no ROS nodes or simulator. For each
original dispatch, check the complete received projection, observation, F1,
C0 masks and A2 choices before changing only the timing of /merge_map.
Recompute seed connections. The local navigation grids, Nav2 costmaps, TF,
peer masks, goal history and plans are the ones from that same decision.
"""
import csv
from collections import defaultdict
import json
import math
import re
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace


OUT = Path('results/tb-allocation')
NS = 10**9
DELAYS = (.3,.5,5.)


def read(path):
    return json.loads(path.read_bytes())


def compact(obj):
    return json.dumps(obj,separators=(',',':'),allow_nan=False)


def require(test,reason):
    if not test:
        raise ValueError(reason)


def events(case,kinds):
    with (case/'controller/allocation-events.jsonl').open() as stream:
        for i,line in enumerate(stream,1):
            if line.startswith('{"kind": ') and line.split('"',4)[3] in kinds:
                yield i,json.loads(line)


def costmaps(dbfile,result):
    """Match by robot, type and unique source stamp. Bag timestamps are not delivery times."""
    import sqlite3
    from contextlib import closing
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import deserialize_message
    from tools.exp04.replay import ROBOTS
    with closing(sqlite3.connect(f'file:{dbfile}?mode=ro&immutable=1',uri=True)) as conn:
        for name,data in conn.execute(
            "SELECT t.name,m.data FROM messages m JOIN topics t ON m.topic_id=t.id "
            "WHERE t.type='nav_msgs/msg/OccupancyGrid' AND t.name IN (?,?,?)",
                tuple(f'/{r}/local_costmap/costmap' for r in ROBOTS)):
            grid = deserialize_message(data,OccupancyGrid)
            t = grid.header.stamp
            k = (name.split('/')[1],t.sec*NS+t.nanosec)
            result[k] = grid if k not in result else None


def select(snap,costs,central,original):
    import numpy as np
    from tools.exp04 import replay,adapter
    from tools.exp05.assignment import select_joint
    from multi_robot_exploration import frontier
    from multi_robot_exploration.joint import _base_slot_mask,slot_mask
    from diagnose import observed_row
    from seed_connection_ros import connect_seed
    allocator = snap.allocator()
    allocator.map = central
    allocator.room_coordination_active = lambda: bool(allocator.history) or any(
        r.state!='idle' for r in allocator.robots.values())
    adapter.install_allocator(type(allocator),'F1')
    seeds = replay._index(snap.events,'gz01_seed_connection')
    records = []
    own = {r:replay._project(snap.own[r],snap.transforms[r],central) for r in replay.ROBOTS}

    def seed(robot,grid,local,shared_inflated,local_inflated,start,*,routing_shared_cells):
        # Use the source-time transform logged by connect_seed. Re-run the
        # real Nav2 seed and exclusion checks with the new shared occupancy.
        row = seeds[robot]
        cost = costs.get((robot,round(row['source_stamp']*NS)))
        require(cost is not None and cost.header.frame_id==row['frame'],'missing/ambiguous costmap')
        require(0<=max(row['source_age_s'],row['receipt_age_s'])<=1,'outside original seed freshness')
        dx,dy,yaw = row['local_from_shared']
        transform = SimpleNamespace(translation=SimpleNamespace(x=dx,y=dy),
                rotation=SimpleNamespace(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))
        tf = SimpleNamespace(lookup_transform=lambda *args:SimpleNamespace(transform=transform))
        node = SimpleNamespace(allocator=allocator,now=lambda:allocator.now,record=records.append,
               tf={robot:tf},navigation_costmaps={robot:(cost,row['receipt_stamp'])},system_variant='peer-compact-v1')
        if snap.shared:
            h,w = local.shape
            raw = own[robot]
            local = np.where(local>0,local,raw)
            local_inflated = np.where(local_inflated>0,local_inflated,
                                      frontier.costmap(raw,w,h,grid['resolution']))
        return connect_seed(node,robot,grid,local,shared_inflated,local_inflated,start,
                            routing_shared_cells,use_approved_shared_route=snap.shared)

    allocator.seed_connection = seed
    obs = replay.observe(allocator)
    act,detail = select_joint(obs,'A2')
    if original:
        require(len(records)==3,'seed connection count')
        for r in records:
            saved = seeds[r['robot']]
            for k,v in r.items():
                if k!='local_from_shared':
                    require(json.loads(compact(v))==saved.get(k),'seed mismatch '+k)
        d = snap.decision
        require(observed_row(obs)==d['observed_state_and_candidates'],'observation mismatch')
        checks = [(e['robot'],e['target'],e['separation_by_peer_m'],e['admitted'])
                  for e in snap.events['active_route_guard_candidate']]
        require(allocator.route_checks==checks,'active route mismatch')
        for mask,key in ((_base_slot_mask,'original_conditional_masks'),(slot_mask,'actual_conditional_masks')):
            require(np.array_equal([mask(obs,i,act.choices[:i]) for i in range(3)],d[key]),'mask mismatch')
        # The generic policy trace stores the admitted action in both choice
        # fields. The actual pre-admission A2 intent is in exp05_selector_action.
        require(list(act.choices)==d['choices']==original['choices']==snap.events['rl_joint_action'][0]['choices']
                and list(detail['raw_choices'])==original['raw_choices'],'A2 action mismatch')
    choices = list(act.choices)
    actions = [[round(x,6) for x in obs['candidates'][idx]['position']] if idx>=0
               else 'KEEP' if idx==-1 else 'WAIT' for idx in choices]
    return actions,choices,obs['valid_counts']


def replay_case(case,databases,only=None):
    import numpy as np
    from tools.exp04 import replay
    from tools.tb_comm.limits import with_limits
    from tools.tb_t98.map_identity import grid_identity
    from multi_robot_exploration.observations import project_observed
    # Waffle verifies active routes even before shared navigation is enabled.
    snapshot = with_limits(replay._snapshot,[
        ("shared = bool(events['active_route_guard_snapshot'])","shared = bool(events['shared_navigation_grid'])"),
        ("        snapshot, = events['active_route_guard_snapshot']",
         "    if events['active_route_guard_snapshot']:\n        snapshot, = events['active_route_guard_snapshot']")])
    costs = {}
    for db in databases:
        costmaps(db,costs)
    plans,blocked,lines,selectors = {},set(),{},{}
    for ln,e in events(case,{'exp02_nav2_plan','hq_dispatch_deferred','traditional_real_decision','exp05_selector_action'}):
        if e['kind']=='exp02_nav2_plan' and e['frame']=='map':
            key = e['robot'],round(e['plan_g']*NS)
            points = e['points']
            plans[key] = points if plans.get(key,points)==points else None
        if e['kind']=='hq_dispatch_deferred' and e['blocked_robots']:
            blocked.add(e['decision_id'])
        if e['kind']=='traditional_real_decision':
            lines[e['decision_id']]=ln
        if e['kind']=='exp05_selector_action':
            selectors[e['decision_id']]=e
    peers = {e['sequence']:e for e in map(json.loads,(case/'peer-keepout.jsonl').open())}
    publications = defaultdict(list)
    for p in map(json.loads,(case/'shared-navigation-map-publication.jsonl').open()):
        if p.get('phase')=='shared_navigation':
            publications[p['topic'],p['map_stamp']].append(p)
    stalled = {(e['robot'],e['token'],e['uuid']) for e in read(case/'controller/nav-progress-guard.json')['events']
               if e['kind']=='stall_failed_target_after_real_canceled'}
    capture = case/'central-map-capture'
    samples = read(capture/'index.json')['samples']

    def received(cutoff):
        sample = next(r for r in reversed(samples) if r['capture_node_sim_ns']<cutoff)
        g = replay.deserialize_message((capture/sample['cdr_file']).read_bytes(),replay.OccupancyGrid)
        cells = np.asarray(g.data).reshape(g.info.height,g.info.width)
        p = g.info.origin.position
        array = project_observed(cells,g.info.resolution,(p.x,p.y))
        require(sample['source_stamp_ns']==round(replay.stamp(g)*NS),'source stamp mismatch')
        return array,sample

    for batch in replay._decisions(case):
        batch['stall_failures']=stalled
        decision, = batch['traditional_real_decision']
        i = decision['decision_id']
        if only and i not in only:
            continue
        time = round(decision['sim']*NS)
        common = dict(task=case.parent.name,case=case.name,block=case.name[:2],decision=i,g=time/NS,
                      line=lines[i],exact=False)
        try:
            require(i not in blocked,'dispatch deferred')
            for r,plan in batch['active_route_guard_snapshot'][0]['plans'].items():
                require(plans.get((r,plan['plan_sim_ns'])),'missing/ambiguous active plan')
            snap = snapshot(case,batch,peers,publications,plans)
            if snap.shared:
                for r,g in snap.navigation.items():
                    stamps = {s:replay.stamp(v) for s,v in snap.own.items()}
                    pub, = [p for p in publications[f'/{r}/shared_navigation/link_map',replay.stamp(g)]
                            if p['source_stamps']==stamps]
                    g.info.map_load_time.sec,g.info.map_load_time.nanosec = divmod(pub['map_load_sim_ns'],NS)
                    require(grid_identity(g)==pub['grid_identity'],'shared grid identity')
            original,indices,counts = select(snap,costs,snap.central,selectors[i])
            live,source = received(time)
            require(np.array_equal(live,snap.central['cells']) and source['source_stamp_ns']==round(
                snap.central['stamp']*NS),'latest C91 capture differs from HQ')
            common.update(exact=True,source_g=source['source_stamp_ns']/NS,capture_g=source['capture_node_sim_ns']/NS,
                          cdr=source['cdr_file'],actions=compact(original),indices=compact(indices),
                          valid_counts=compact(counts))
        except (ValueError,KeyError) as error:
            for delay in DELAYS:
                yield dict(common,delay_s=delay,excluded=str(error))
            continue
        for delay in DELAYS:
            array,old = received(time-round(delay*NS))
            cells = int(np.count_nonzero(live!=array))
            # Only the central fused grid and its real source stamp change.
            previous = dict(snap.central,cells=array,stamp=old['source_stamp_ns']/NS)
            other,idx,valid = select(snap,costs,previous,False)
            changed = [r for r,a,b in zip(replay.ROBOTS,original,other) if a!=b]
            yield dict(common,delay_s=delay,older_cdr=old['cdr_file'],older_capture_g=old['capture_node_sim_ns']/NS,
                older_source_g=previous['stamp'],different_cells=cells,older_actions=compact(other),
                older_indices=compact(idx),older_valid_counts=compact(valid),changed=len(changed),
                changed_robots=','.join(changed),excluded='')


def late_results():
    """Identify successful GetResult replies outstanding at an actual allocation."""
    from tools.tb_sync.inputs import read as raw
    sources = ['tb-wifi-motion/single/attempts.csv','tb-wifi-motion/dual/attempts.csv',
               'tb-wifi-motion/dual/reviews.csv','tb-hold-delay/attempts.csv']
    n = slots = 0
    for source in sources:
        with (Path('results')/source).open() as f:
            rows = list(csv.DictReader(f))
        for row in rows:
            if row['outcome'] not in ('reached','not_reached_within_budget'):
                continue
            case = Path('local-runs')/row['task']/row['case']
            a = read(case.parent/'audit'/f'{case.name}.json')
            decisions = list(events(case,{'traditional_real_decision'}))
            n += 1
            slots += len(decisions)
            for uid,action in a['actions'].items():
                if action.get('raw_status')!=4 or not action.get('terminal_g'):
                    continue
                robot = action['robot']
                idx = int(robot[2])
                motion = a['gateway']['robots'][robot]['ports']['motion']['events']
                revoke, = [e['sim_ns'] for e in motion if e['kind']=='revoked' and e['uuid']==uid]
                for line,decision in decisions:
                    g = decision['sim']
                    if not revoke<round(g*NS)<round(action['terminal_g']*NS):
                        continue
                    obs = decision['observed_state_and_candidates']
                    state = obs['robots'][idx-1]
                    require(state['action_uuid']==uid and state['state']=='active','different HQ goal')
                    trace = a['gateway']['continuity']['action_status'][robot]['trace']
                    status = next(e for e in trace if [uid,4] in e['states'])
                    require(status['clock_ns']<round(g*NS),'status not yet terminal')
                    calls = re.finditer(rb'\{"kind": "tb_t98_action_request", [^{}]+\}',
                                         raw(case/'network-gateway.json'))
                    request, = [e for e in (json.loads(m.group()) for m in calls)
                                if e['uuid']==uid and e['flow']%20==2 and e['forwarded']]
                    frames = re.finditer(rb'\{"sequence": \d+, [^{}]+\}',raw(case/'ros-delay-queue.json'))
                    reply = next(e for e in (json.loads(m.group()) for m in frames)
                                 if e['flow']==request['flow']+1 and e['rpc_id']==request['rpc_id'])
                    with (case/'wifi/txrx.csv').open() as f:
                        ledger = [r for r in csv.DictReader(f) if int(r['channel'])==idx
                                  and int(r['id'])<=reply['sequence']]
                    result, = [r for r in ledger if int(r['id'])==reply['sequence']]
                    barrier = max((r for r in ledger if r!=result),key=lambda r:int(r['rx_ns']))
                    require(int(result['rx_ns'])==reply['wifi_rx_ns'] and
                            reply['release_sim_ns']>=int(barrier['rx_ns']),'TCP/FIFO evidence')
                    yield dict(task=case.parent.name,case=case.name,arm=row['arm'],source=source,
                        robot=robot,uuid=uid,decision=decision['decision_id'],line=line,g=g,
                        motion_revoked_g=revoke/NS,local_success_g=status['clock_ns']/NS,
                        flow=reply['flow'],rpc=request['rpc_id'],mr3=reply['sequence'],
                        admitted_g=reply['wifi_admit_ns']/NS,tcp_g=reply['wifi_rx_ns']/NS,
                        worker_step_g=reply['wifi_step_ns']/NS,release_g=reply['release_sim_ns']/NS,
                        hq_terminal_g=action['terminal_g'],prior_last_mr3=barrier['id'],
                        prior_flow=barrier['flow'],prior_bytes=barrier['bytes'],
                        prior_tcp_g=int(barrier['rx_ns'])/NS,observed_state=state['state'],
                        candidates=sum(c['robot']==robot for c in obs['candidates']),
                        valid_count=obs['valid_counts'][idx-1],keep_mask=obs['keep_mask'][idx-1],
                        choice=decision['choices'][idx-1])
    print('GetResult checks:',n,'windows,',slots,'allocation slots')


def run_case(case,tmp,only=None):
    files = []
    for source in sorted((case/'bag').glob('bag_*.db3*')):
        if source.suffix=='.zst':
            db = Path(tmp)/source.stem
            with db.open('wb') as f:
                subprocess.run(['zstd','-qdc',source],stdout=f,check=True)
            files.append(db)
        elif source.suffix=='.db3':
            files.append(source)
    data = subprocess.check_output(['bash','net01/ros-python.sh','-m',__spec__.name,
                                    case,compact(only),*files])
    return json.loads(data)


def summarize(rows):
    from collections import Counter
    for delay in DELAYS:
        for layout in ('x','z','p','all'):
            totals = Counter()
            for r in rows:
                if float(r['delay_s'])!=delay or layout!='all' and r['block'][0]!=layout:
                    continue
                totals['slots'] += 1
                if r['excluded']:
                    continue
                a,b = json.loads(r['actions']),json.loads(r['older_actions'])
                x,y = [{i for i,k in enumerate(seq) if isinstance(k,list)} for seq in (a,b)]
                # Coordinates stored in metres on the 5 cm lattice. Compare
                # squared micrometres to keep exactly 0.5 m out of the count.
                far = sum(sum(round((u-v)*1e6)**2 for u,v in zip(a[i],b[i]))>500000**2 for i in x&y)
                totals.update(exact=1,first_slots=float(r['g'])==25,
                    first_changes=float(r['g'])==25 and a!=b,
                    idle_slots=a!=['KEEP']*3,cells_changed_slots=int(r['different_cells'])>0,
                    action_changed_slots=a!=b,changed_robot_slots=int(r['changed']),
                    original_new_goals=len(x),older_new_goals=len(y),both_new_goals=len(x&y),
                    same_robot_different_target=sum(a[i]!=b[i] for i in x&y),
                    over_half_m_goals=far,over_half_m_slots=far>0,
                    assigned_set_changes=x!=y,lost_new_goals=len(x-y),gained_new_goals=len(y-x),
                    swaps=bool(x-y and y-x))
            yield dict(delay_s=delay,layout=layout,**totals)


def host():
    from .paired import write
    rows = []
    with (Path('results/tb-hold-delay/attempts.csv')).open() as stream:
        controls = [r for r in csv.DictReader(stream) if r['map_delay_s']=='0' and
                    r['outcome'] in ('reached','not_reached_within_budget')]
    with tempfile.TemporaryDirectory(dir='local-runs') as tmp:
        for r in controls:
            case = Path('local-runs')/r['task']/r['case']
            batch = run_case(case,tmp)
            rows.extend(batch)
            print(r['task'],len(batch),sum(b['exact'] for b in batch),flush=True)
    OUT.mkdir(exist_ok=True)
    write(OUT/'timing.csv',rows)
    write(OUT/'timing-summary.csv',list(summarize(rows)))
    write(OUT/'timing-terminal.csv',list(late_results()))


if __name__=='__main__':
    if len(sys.argv)>1:
        print(compact(list(replay_case(Path(sys.argv[1]),map(Path,sys.argv[3:]),json.loads(sys.argv[2])))))
    else:
        host()
