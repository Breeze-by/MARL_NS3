"""Freshness contract for the simulation-time MR3 study only."""
import inspect
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]
ENTRYPOINTS = ('tools/tb_compare/hq.py', 'tools/tb_t98/transport_qos.py', 'tools/tb_t98/ports.py')
SOURCE = dict(odom_max_age_sim_s=1.40, correction_max_age_sim_s=1.55, allowance_sim_s=1.,
              scope='Waffle simulation only. Base source ages plus two 0.50-s MR3 legs.')
RECEIPT = dict(health_max_age_sim_s=.80, bound_mask_max_age_sim_s=.80,
               observer_heartbeat_max_age_sim_s=.80, projected_odom_max_age_sim_s=.80,
               scope='Waffle simulation only. Include the G20 transition and one heartbeat interval.')
MASK_NS = 800_000_000


def install_profile(source, receipt):
    """Also embedded in the two isolated C91 entries, which cannot read study data."""
    import execution_profile

    load = execution_profile.load_profile

    def profile(identifier):
        config = load(identifier)
        if identifier == execution_profile.WALL_TRANSPORT_PROFILE_ID:
            config['source_freshness'].update(source)
            config['receipt_freshness'].update(receipt)
        return config

    execution_profile.load_profile = profile


def install_gateway():
    sys.path.insert(1, str(ROOT/'net01'))
    install_profile(SOURCE, RECEIPT)
    from delivery_guard import DeliveryGuard
    from action_wire import ActionWire

    init, poll = ActionWire.__init__, ActionWire.poll_readiness

    def initialize(action, *args, **kwargs):
        init(action,*args,**kwargs)
        if action.robot is None:
            if action.business_clock_basis != 'ros-sim-v1' or action.timeout != 500_000_000:
                raise ValueError('Expected C91 readiness on the ROS simulation clock')
            action.timeout = 800_000_000
            action._transport_event('study_readiness',limit_ns=action.timeout)

    def poll_readiness(action):
        if action.robot is None:
            now = action.now()
            for robot in action.robots:
                if action.ready[robot] and now-action.ready_received[robot]>500_000_000:
                    action._transport_event('previous_readiness_limit',robot=robot,
                                            gap_ns=now-action.ready_received[robot])
        return poll(action)

    ActionWire.__init__ = initialize
    ActionWire.poll_readiness = poll_readiness

    # Sample the previous receipt before the real guard refreshes it. Its
    # original methods still check the full interval and own all stop actions.
    def watch(receive, field):
        def observed(guard, *args, **kwargs):
            if guard.armed:
                now = guard.sim_now_ns()
                gap = now - getattr(guard,field+'_receipt_sim_ns')
                if gap > 600_000_000:
                    guard.events.append(dict(kind='previous_receipt_limit', field=field,
                                             sim_ns=now, gap_ns=gap))
            return receive(guard,*args,**kwargs)
        return observed

    DeliveryGuard.receive_health = watch(DeliveryGuard.receive_health,'health')
    DeliveryGuard.receive_bound = watch(DeliveryGuard.receive_bound,'mask')


def install_ports():
    # Install after QoS construction. The DDS histories and all goal, clock
    # and stop checks keep the release settings.
    from tools.tb_t98 import motion
    motion.MASK_MAX_AGE_NS = MASK_NS
    clock = motion.MotionPermission.clock

    def observed(gate, stamp):
        previous = gate.now
        clock(gate,stamp)
        if gate.halted or stamp == previous or stamp < motion.START_NS:
            return
        gap = stamp - gate.mask
        data = gate.report.setdefault('mask_age',dict(limit_ns=MASK_NS, max_ns=0, over_600ms_ticks=0))
        data['max_ns'] = max(data['max_ns'],gap)
        data['over_600ms_ticks'] += int(gap > 600_000_000)

    motion.MotionPermission.clock = observed


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'Unknown study overlay site: {old}')
    return text.replace(old,new)


def overlays(task):
    return [task/'comm'/Path(name).name for name in ENTRYPOINTS]


def overlay(task, runner, arm, seed):
    # run_network_case imports this runner BEFORE binding its load_profile
    # alias. Both NetworkObserver profile reads must see the same settings.
    text = runner.read_text()
    site = 'import rclpy\n'
    text = replace_once(text,site,site+'''
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.tb_comm import limits
limits.install_profile(limits.SOURCE, limits.RECEIPT)
''')
    site = '        from tools.tb_t98.runtime import Monitor\n'
    text = replace_once(text, site, '        from tools.tb_comm.wire import install\n'
                       f'        install({arm!r}, {seed})\n'+site)
    runner.chmod(0o644)
    runner.write_text(text)
    runner.chmod(0o444)

    # Only the new boot namespace sees these read-only derived files. Mount
    # before endpoint isolation so C91 gets the same limits without gaining
    # access to the study, audit files, map truth or other endpoints.
    (task/'comm').mkdir()
    central = inspect.getsource(install_profile)+f"\nif __name__ == '__main__':\n    install_profile({SOURCE!r}, {RECEIPT!r})\n"
    mounts = {}
    for source, output in zip(ENTRYPOINTS,overlays(task)):
        text = (ROOT/source).read_text()
        if output.name == 'ports.py':
            site = "if __name__ == '__main__':\n"
            text = replace_once(text,site,site+'    from tools.tb_comm.limits import install_ports\n'
                                               '    install_ports()\n')
        else:
            site = "if __name__ == '__main__':\n"
            text = replace_once(text,site,central+site)
        output.write_text(text)
        output.chmod(0o444)
        mounts[output.name] = '/mnt/'+source
    shim = task/'shim/bwrap'
    site = "            shim = '/mnt/'"
    shim.write_text(replace_once(shim.read_text(), site, f"""            for name, target in {mounts!r}.items():
                source = Path(__file__).resolve().parents[1]/'comm'/name
                argv[pos:pos] = ['--ro-bind', str(source), target]
"""+site))


def with_limits(function, replacements):
    """Reuse the bound verifier, including its PID, provenance and delivery checks."""
    text = inspect.getsource(function)
    for old, new in replacements:
        if old not in text:
            raise ValueError(f'Unknown freshness verifier: {old}')
        text = text.replace(old,new)
    namespace = {}
    exec(compile(text,inspect.getfile(function),'exec'),function.__globals__,namespace)
    return namespace[function.__name__]


def install_audit():
    from tools.tb_t98 import gateway_audit as audit
    post = audit.post_case
    post.freshness_application_proof = with_limits(post.freshness_application_proof,[
        ("'ODOM_MAX_AGE':.7","'ODOM_MAX_AGE':1.4"),
        ("'CORRECTION_MAX_AGE':.85","'CORRECTION_MAX_AGE':1.55"),
        ('.6','.8'), ('.5}', '.8}'), (':.5,',':.8,'), ('!=.5)', '!=.8)'),
        ('600_000_000','800_000_000')])
    masks = with_limits(audit.check_masks,[
        ('if odom > .70+1e-6 or correction > .85+1e-6:',"""if odom > .70+1e-6 or correction > .85+1e-6:
                    phases[when]['over_original_source_age'] += 1
                if odom > 1.40+1e-6 or correction > 1.55+1e-6:""")])

    def check(case, gateway, queue, session, ports, continuity):
        events = gateway['action_reliability']['C']['events']
        policy, = (e for e in events if e['kind']=='study_readiness')
        if policy['limit_ns'] != 800_000_000 or policy['business_clock_basis'] != 'ros-sim-v1':
            raise ValueError('Unexpected C91 readiness policy')
        continuity['previous_readiness_limits'] = [e for e in events if e['kind']=='previous_readiness_limit']
        continuity['previous_receipt_limits'] = {
            robot:[e for e in guard['events'] if e['kind']=='previous_receipt_limit']
            for robot,guard in gateway['guards'].items()}
        return masks(case,gateway,queue,session,ports,continuity)

    audit.check_masks = check


def evidence(case, audit):
    from tools.exp02.analyze import jsonl
    gateway = audit['gateway']
    data = gateway['continuity']
    masks = {r:v['ports']['motion']['mask_age'] for r,v in gateway['robots'].items()}
    if any(row['limit_ns'] != MASK_NS or row['max_ns'] > MASK_NS for row in masks.values()):
        raise ValueError('Wrong robot mask age contract')
    end = data['end_sim_ns']
    health = [round(row['received_R_ros_sim']*1e9) for row in jsonl(case/'events.jsonl')
              if row['kind']=='peer_receipt_clock']
    projected = [r['receipt'] for state in jsonl(case/'peer-keepout.jsonl')
                 if 20 <= state['generated_sim'] < end/1e9 for r in state['ages'].values()]
    return dict(source=SOURCE,receipt=RECEIPT,robot_mask_age=masks,action_readiness_limit_ns=800_000_000,
                action_readiness_polls_over_500ms=data['previous_readiness_limits'],
                armed_guard_receipt_over_600ms=data['previous_receipt_limits'],
                observer_receipt_over_600ms=sum(b-a>600_000_000 for a,b in zip(health,health[1:])
                                                if 20_000_000_000 <= b < end),
                projected_odom_over_500ms=sum(t>.5 for t in projected),
                bridge_source_over_700_or_850ms={r:v['phases']['autonomy'].get('over_original_source_age',0)
                                                for r,v in data['masks'].items()},
                scope='Robot mask age by active clock tick, armed guard arrival gaps, in-window '
                      'observer gaps and per-robot odom projections, bridge by mask generation phase.')
