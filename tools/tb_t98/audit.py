"""Post-exit Waffle audit for the independent central T98 stop contract."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
from unittest.mock import patch

from tools.exp02 import analyze as physical, run
from tools.exp05.maps_audit import read, save
from tools.tb_compare import audit as original, prepare
from tools.tb_t98.cadence import HQ_REVISION, MOTION, STATIC_TF, schedule_ns
from tools.tb_t98.thresholds import START_NS, BUDGET_NS, audit_capture, load_ready_reference


NS = physical.NANO
DEADLINE = START_NS + BUDGET_NS
EARLY = 't98_reached'
BUDGET = 'simulation_budget'


def launch_child_failures(path):
    """ROS launch can return zero even when one of its children crashes on shutdown."""
    died = re.compile(r'\[([^\]]+)\]: process has died \[pid (\d+), exit code (-?\d+),')
    shutdown = False
    failures = []
    with path.open(errors='replace') as stream:
        for number, line in enumerate(stream, 1):
            if 'user interrupted with ctrl-c (SIGINT)' in line or "sending signal 'SIGINT'" in line:
                shutdown = True
            match = died.search(line)
            if not match:
                continue
            label, pid, value = match.groups()
            code = int(value)
            if shutdown and code == -signal.SIGINT:
                continue  # e.g. the original bound_peer.py on normal Ctrl-C teardown
            endpoint = re.search(r'/endpoint\.py (tb[123]|central) (\S+)', line)
            failures.append(dict(line=number, label=label, pid=int(pid), exit_code=code,
                signal=signal.Signals(-code).name if code < 0 else None, during_shutdown=shutdown,
                endpoint=endpoint[1] if endpoint else None,
                executable=Path(endpoint[2]).name if endpoint else label))
    return failures


def validate_exit(proof, journal, result, host, network):
    """The old proof records closure of early runs, never full-budget success."""
    reason = result['end_reason']
    expected = {EARLY: 'STOPPED_WITH_CLOSURE', BUDGET: 'QUALIFIED_WINDOW'}
    exit_row, = (e for e in journal if e['state'] == 'HOST_EXITED')
    if (reason not in expected or journal[-1]['state'] != expected[reason]
            or exit_row['returncode'] != 0 or journal[-1]['host_returncode'] != 0
            or host['runner_exit'] != 0 or host['hub_exit'] != 0
            or network['network_run_integrity'] is not True
            or proof['original_run_stop_network_qualification'] is not (reason == BUDGET)):
        raise ValueError('Unqualified termination or host/network failure')
    checks = proof['engineering_checks']
    if (not all(checks[k] is True for k in run.run_batch.ENGINEERING_GATES)
            or not all(v is True for v in checks.values())
            or not all(result[k] is True for k in ('smoke_started', 'preflight', 'run_integrity',
                                                  'observed_stop', 'lifecycle_pause_healthy'))
            or proof['original_run_integrity'] is not True or proof['original_end_reason'] != reason
            or any(proof[k] for k in ('original_run_error', 'original_hazard',
                                       'original_gateway_failure', 'observer_error_events'))
            or result['error'] or result['hazard'] or result.get('stop_error')):
        raise ValueError('Original safety, timing or process checks did not pass')
    window = proof['actual_window']
    end_ns = round(window['end'] * NS)
    if (window['start'] != result['autonomy_start_sim'] or round(window['start'] * NS) != START_NS
            or round(result['sim_elapsed'] * NS) != end_ns - START_NS
            or round(window['duration'] * NS) != end_ns - START_NS
            or (reason == BUDGET and end_ns < DEADLINE)
            or (reason == EARLY and not START_NS <= end_ns <= DEADLINE)):
        raise ValueError('Unexpected autonomy interval')


def check_exit(case):
    task, name = case.parent, case.name
    journal = [e for e in physical.jsonl(task/'execution.jsonl') if e['slot'] == name]
    if not journal or journal[-1]['state'] not in ('QUALIFIED_WINDOW', 'STOPPED_WITH_CLOSURE'):
        raise ValueError(f'{case}: wait for the original closure proof')
    slot = read(task/'prepared'/f'{name}.json')['slot']
    path = task/'post-exit'/name/'proof.json'
    proof = read(path)
    if slot['case_relative_repo'] != str(case) or journal[-1]['proof'] != str(path):
        raise ValueError('Wrong work order or closure record')
    run.run_batch.verify_post_exit(proof, slot)
    result = read(case/'result.json')
    validate_exit(proof, journal, result, read(task/f'{name}.host-exit.json'),
                  read(task/f'{name}.network-integrity.json'))
    bounds = [e for e in physical.jsonl(case/'events.jsonl') if e['kind'] in
              ('exploration_command', 'smoke_bound', 'error')]
    if ([e['kind'] for e in bounds] != ['exploration_command', 'smoke_bound']
            or bounds[1]['reason'] != result['end_reason']
            or [e['sim'] for e in bounds] != [proof['actual_window'][k] for k in ('start','end')]):
        raise ValueError('Stop event and recorded window disagree')
    return proof


def decision_prefix(proof, period_s=5):
    """At a slot exactly on the stop boundary, use the original entry ACK."""
    barrier = proof['decision_boundary_barrier']
    slots = [a['planned_sim_ns'] for a in barrier['matched']]
    end = round(proof['actual_window']['end'] * NS)
    schedule = schedule_ns(period_s)
    required = [slot for slot in schedule if slot < end]
    if (not barrier['pass_'] or barrier['errors'] or proof['actual_attempt_count'] != len(slots)
            or any(a['actual_sim_ns'] != a['planned_sim_ns'] for a in barrier['matched'])
            or (slots != required and not (end in schedule
                                             and slots == required + [end]))):
        raise ValueError('Invalid physical decision prefix')
    return slots


def check_thresholds(online, measured, session, end_ns, reason):
    """An early stop is accepted only on the same first valid central CDR."""
    if ((online['session_id'],online['start_sim_ns'],online['bound_sim_ns'],online['end_reason'])
            != (session,START_NS,end_ns,reason)):
        raise ValueError('Online witness belongs to a different run or interval')
    # The online reader drains through the bound before writing its summary.
    if any(online[k] != measured[k] for k in ('t95','t98','T95_s','T98_s','status',
                                              'samples','quality_valid_samples')):
        raise ValueError('Online and archived central evidence differ')
    if 'quality_rejections' in online and online['quality_rejections'] != measured['quality_rejections']:
        raise ValueError('Central map quality reasons differ')
    hit = measured['t98']
    if hit is not None:
        available = online['t98_available_monotonic_ns']
        bound = online['bound_monotonic_ns']
        if (hit['capture_node_sim_ns'] > min(end_ns,DEADLINE) or available is None
                or (reason == EARLY and available > bound)
                or (reason == BUDGET and available < bound)):
            raise ValueError('T98 timestamp conflicts with the stop reason')
    elif reason == EARLY:
        raise ValueError('Early exit without a valid T98 inside the observed window')
    return measured


def receipts(case, ready, slots):
    """Check the original EXP-05 installer and all actually observed F0/F1 slots."""
    from room_coordination import plain_selector, route_admission

    task, name = case.parent, case.name
    used = read(task/f'{name}.admission-used.json')
    boot = read(case/'exp02-hq-bootstrap.json')
    session = ready['network']['session_id']
    config = ready['exp05_maps']
    variant = config['assignment_variant']
    coord = ready['coordination_variant']
    if (sha256((task/'ready'/f'{name}.json').read_bytes()).hexdigest() != used['ready_sha256']
            or ready['case_relative_phase'] != str(case) or boot['session'] != session
            or boot['source_bindings'] != ready['exp02']['source_bindings']
            or coord['hq_bootstrap'] != 'tools/tb_compare/hq.py'
            or boot['argv'][:2] != ['-B', '/mnt/'+coord['hq_bootstrap']]):
        raise ValueError('Consumed work order or HQ entry mismatch')
    kinds = {'hq_safety_applied', 'hq_cancel_fault', 'exp05_selector_action', 'exp05_selector_applied', 'room_plain_selector_action',
             'room_plain_selector_applied', 'traditional_real_decision', 'rl_joint_action', 'goal_reserved',
             'gz01_allocation_wall', 'exp02_hq_workorder', 'room_counterflow_applied', 'exp04_candidates'}
    events = defaultdict(list)
    for row in physical.jsonl(case/'controller/allocation-events.jsonl'):
        if row['kind'] in ('rl_real_inference','exp03_h11_installed','exp03_h11_intent'):
            raise ValueError(f"Unexpected {row['kind']}")
        if row['kind'] in kinds:
            events[row['kind']].append(row)
    if ready['tb_t98'].get('motion_revision') == MOTION:
        safety, = events['hq_safety_applied']
        if safety['revision'] != MOTION or events['hq_cancel_fault']:
            raise ValueError('Unexpected HQ safety configuration or cancellation fault')
        if ready['tb_t98'].get('hq_revision') == HQ_REVISION and (
                safety['hq_revision'] != HQ_REVISION or safety['map_depth'] != 10):
            raise ValueError('HQ map subscriptions do not match the sealed revision')
    route, = events['room_counterflow_applied']
    order, = events['exp02_hq_workorder']
    if not (order['mode'] == 'exploration' and order['frontier_policy_and_c0_route_checks']
            and order['map'] == config['map'] and order['workorder'] == '/mnt/'+ready['exp02']['workorder']
            and route['revision'] == coord['coordination_revision'] == route_admission.REVISION
            and route['prefix_m'] == route_admission.PREFIX_M
            and route['separation_m'] == ready['actual_parameters']['initial_route_pair_centreline_separation_m']):
        raise ValueError('Original C0 installation mismatch')
    active, other = ('room_plain_selector','exp05_selector') if variant == 'A0' else (
                     'exp05_selector','room_plain_selector')
    installed, = events[active+'_applied']
    events['reference'] = events[active+'_action']
    if (events[other+'_applied'] or events[other+'_action'] or route['pid'] != installed['pid']
            or coord['plain_marker'] != active+'_applied' or coord['plain_revision'] != installed['revision']):
        raise ValueError('Mixed or unexpected assignment installer')
    if variant == 'A0':
        if (installed['revision'] != plain_selector.REVISION
                or installed['reference_speed_m_s'] != plain_selector.REFERENCE_SPEED_M_S
                or installed['overlap_radius_m'] != plain_selector.OVERLAP_RADIUS_M
                or installed['allocation_period_sim_s'] != plain_selector.ALLOCATION_PERIOD_SIM_S):
            raise ValueError('A0 parameters changed')
    elif any((e['variant'], e['revision'], e['session_id']) != (variant, 'exp05-f0-c0-v1', session)
             for e in (installed, *events['reference'])):
        raise ValueError('EXP-05 selector identity changed')
    decisions = events['traditional_real_decision']
    stages = events['exp04_candidates']
    if len(decisions) != len(slots) or len(stages) != (len(slots) if config['frontier_variant']=='F1' else 0):
        raise ValueError('Decision or frontier count differs from the verified prefix')
    for seq,(d,stamp) in enumerate(zip(decisions,slots),1):
        obs = d['observed_state_and_candidates']
        if (d['sequence'] != seq or d['decision_id'] != seq or d['arm'] != 'traditional' or d['nn_forward_expected']
                or obs['joint_assignment_rule'] != 'maximum-participation-v1'
                or round(obs['sim_stamp']*NS) != stamp):
            raise ValueError(f'Invalid decision at {seq}')
        if stages:
            f = stages[seq-1]
            if (f['variant'] != 'F1' or f['decision_id'] != seq or f['map_version'] != obs['map_version']
                    or f['candidates'] != obs['candidates']):
                raise ValueError(f'Unexpected F1 candidates at {seq}')
    return variant, session, events


def physical_audit(case, ready, window):
    """Clip EXP-02's observer analysis to smoke_bound, keeping the sealed order."""
    task = case.parent
    path = task/f'analysis-{case.name}'
    order = read(Path(ready['exp02']['workorder']))
    # EXP-02 accepts an evaluation order separately from its runtime input.
    order['window_g'] = [window['start'],window['end']]
    if ready['tb_t98'].get('motion_revision') == MOTION:
        stop, = (e for e in physical.jsonl(case/'events.jsonl')
                 if e['kind'] == 'observed_stop' and e['sim'] >= window['end'])
        if not all(stop['drive_received'][r][14] == 1 for r in ('tb1','tb2','tb3')):
            raise ValueError('Final drive latch not observed on all robots')
        order['contact_end_g'] = stop['sim']
    if ready['tb_t98'].get('static_tf') == STATIC_TF:
        order['contact_clock_step_ns'] = round(ready['actual_parameters']['network_native_step_quantum_sim_s']*NS)
    observed = path/'observed-window.json'
    if not observed.exists():
        save(observed,order)
    elif read(observed) != order:
        raise ValueError('Existing observer analysis belongs to a different window')
    plugin = ready['exp02'].get('native_contact_backend')
    calibration = original.ROOT/'local-runs/e02cal/run-20261210-140904/summary.json'
    if plugin:
        from tools.tb_t98.native_contacts import BACKEND, CALIBRATION, LIBRARY, STOP_LIBRARY, require_ready
        loaded = (case/'gzserver.maps').read_text().splitlines()
        for filename in (LIBRARY, STOP_LIBRARY):
            library = task/'observe'/filename
            if plugin != BACKEND or not any(filename in line and int(line.split()[4]) == library.stat().st_ino
                                            for line in loaded):
                raise ValueError(f'Gazebo plugin differs from work order: {filename}')
        require_ready(ready['exp02']['native_contacts'], ready['exp02']['native_world'],
                      ready['network']['session_id'], read(case/'result.json')['gzserver_pid'])
        calibration = CALIBRATION/'summary.json'
        if read(CALIBRATION/'contract.json')['native_backend'] != BACKEND:
            raise ValueError('Wrong native contact calibration')
    options = argparse.Namespace(workorder=observed, observer=None, native=None, wait_trace=None,
        calibration=calibration,
        clock_max_age=.5, model_gap=.30, contact_gap=.25, contact_merge_gap=.15,
        native_gap=.010, native_merge_gap=.005, footprint_risk=.05, plan_max_age=2.,
        plan_endpoint_tolerance=.50)
    summary = path/'summary.json'
    if not summary.exists():
        report = physical.load_case(case,options)[0]
        save(summary,report)
    else:
        report = read(summary)
    if 'contact_end_g' in order and report['contact_window_g'] != [window['start'], order['contact_end_g']]:
        raise ValueError('Contact audit ended before confirmed stop')
    q = report['qualification']
    # original_post_exit_qualified is intentionally false for a shortened run.
    # The caller checks the independent release, stop and first-hit evidence.
    if (report['window_g'] != order['window_g'] or report['case_id'] != case.name or
            not all(q[k] for k in ('autonomy_started','full_window_clock',
                                   'paired_model_coverage','observer_closed'))):
        raise ValueError('Incomplete observation of the actual autonomy interval')
    return report


def action_audit(case, ready, slots, report):
    from tools.exp05 import audit

    variant, session, events = receipts(case, ready, slots)
    if slots:
        # Retain the original 701-vector, masks, intent, KEEP/WAIT, token,
        # reservation, dispatch and UUID checks. Only the receipt set is new.
        with patch.object(audit,'receipts',return_value=(variant,session,events)):
            return audit.analyze(case,maps=True)
    if (report['task_goals'] or audit.read_actions(case)[1] or any(events[k] for k in
            ('reference','rl_joint_action','gz01_allocation_wall','goal_reserved'))):
        raise ValueError('Action evidence without an admitted allocation slot')
    return dict(case=case.name, variant=variant, session=session, totals=dict(decisions=0),
                decisions=[], actions={}, reserved_without_request=[], robots={
                    n:dict(motion_m=r['measured_path_length_m']) for n,r in report['robot_motion'].items()})


def contact_evidence(report, observer, end_ns):
    """Preserve positive receipts even when their preceding /clock was stale."""
    raw = 0
    with observer.open('rb') as stream:
        for line in stream:
            if not line.startswith(b'{"kind":"contacts",') or b'"states":[]' in line:
                continue
            row = json.loads(line)
            stamp = row['source_sim_ns'] or row['clock_sim_ns']
            if stamp is None or START_NS <= stamp <= end_ns:
                for state in row['states']:
                    if not any('ground_plane' in state[k].split('::') for k in
                               ('collision1_name','collision2_name')):
                        raw += 1
    native = report['native_contact']
    count = native['observed_non_ground_episodes']
    ros = report['contact']['model_event_counts']
    contact = dict(ros_qualified=report['qualification']['monitored_contact_coverage'],
                   ros=ros, native_qualified=native['eligible_for_native_stream_comparison'],
                   native=count if count or (native['witness'] or {}).get('packets') else None)
    positive = bool(raw or count or any(k != 'ground' and n for k,n in ros.items()))
    return contact, raw, positive


def qualifies(checked, positive, status):
    return (not positive and not checked.get('launch_child_failures')
            and ('gateway' not in checked or not checked['gateway']['continuity']['errors'])
            and status in ('reached','not_reached_within_budget'))


def evaluate(case, proof):
    from tools.tb_t98.batch import condition, sources

    task, name = case.parent, case.name
    ready = read(task/'ready'/f'{name}.json')
    if ready['tb_t98']['id'] != 'central-quality-t98-v1':
        raise ValueError('Expected an explicitly sealed T98 work order')
    gateway = 'transport' in ready['tb_t98']
    options = {}
    if gateway:
        from tools.tb_t98.baseline import validate_order
        options['transport_check'] = validate_order
    with patch.multiple(prepare, condition=condition, sources=sources):
        original.scene_inputs(read(Path(ready['scene_relative_phase'])),ready, **options)
    if not gateway:
        index = read(case/'central-map-capture/index.json')
        if (ready['network']['comparison_condition'] != 'A0'
                or (index['capture_side'], index['central_application_domain']) != ('R', 92)):
            raise ValueError('Expected legacy A0 central capture in R92')
    runtime = original.check_runtime(case,ready,proof)
    if ready['tb_t98'].get('hq_revision') == HQ_REVISION:
        from tools.tb_t98 import display_boot, factory_query
        runtime['factory_queries'] = factory_query.verify(case, proof['startup_initialization']['factory_fence'])
        runtime['display'] = display_boot.verify(case)
    slots = decision_prefix(proof, ready['tb_t98'].get('decision_period_s',5))
    window = proof['actual_window']
    end_ns = round(window['end'] * NS)
    reason = proof['original_end_reason']
    session = ready['network']['session_id']
    online = read(case/'t98-online.json')
    ref = load_ready_reference(ready,original.ROOT)
    measured = audit_capture(case/'central-map-capture',ref,start_ns=START_NS,end_ns=end_ns)
    coverage = check_thresholds(online,measured,session,end_ns,reason)
    report = physical_audit(case,ready,window)
    checked = action_audit(case,ready,slots,report)
    if gateway:
        from tools.tb_t98.gateway_audit import check_gateway
        checked['gateway'] = check_gateway(case, ready, checked['actions'], proof)
        errors = checked['gateway']['continuity']['errors']
        if errors:
            print(name, 'gateway continuity errors', len(errors), errors[0])
        checked['launch_child_failures'] = launch_child_failures(case/'launch.log')
        if checked['launch_child_failures']:
            print(name, 'abnormal launch child exits', json.dumps(checked['launch_child_failures']))
        if ready['tb_t98'].get('hq_revision') == HQ_REVISION:
            log = (case/'launch.log').read_text(errors='replace')
            pid = runtime['gzserver_pid']
            runtime['native_shutdown'] = (
                'Waffle ports closed, requested native server stop' in log
                and f'Waffle server stop published session={session} pid={pid}' in log
                and f'process has finished cleanly [pid {pid}]' in log)
            if not runtime['native_shutdown']:
                print(name, 'Gazebo native shutdown not confirmed')
    contact_window = report.get('contact_window_g',report['window_g'])
    contact, raw, positive = contact_evidence(report,Path(ready['exp02']['observer']),round(contact_window[1]*NS))
    contact['window_g'] = contact_window
    if ready['exp02'].get('native_contact_backend'):
        contact['native_backend'] = ready['exp02']['native_contact_backend']
    qualified = qualifies(checked,positive,coverage['status']) and runtime.get('native_shutdown', True)
    checked.update(frontier_variant=ready['exp05_maps']['frontier_variant'], coordination_variant='C0',
                   fixed_seeds=ready['fixed_seeds'], map=ready['map'], reference=ready['exp05_maps']['reference'],
                   coverage=coverage, contact=contact, raw_ros_contacts=raw, positive_contact=positive,
                   runtime=runtime, actual_window=window,
                   end_reason=reason, full_window=end_ns>=DEADLINE, observed_window_qualified=qualified,
                   original_run_stop_network_qualification=proof['original_run_stop_network_qualification'])
    save(task/'audit'/f'{name}.json',checked)
    print(name,reason,json.dumps({k:coverage[k] for k in ('T95_s','T98_s','status')}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',type=Path)
    parser.add_argument('--evaluate',action='store_true',help=argparse.SUPPRESS)
    args = parser.parse_args()
    case = args.case.resolve().relative_to(original.ROOT)
    proof = check_exit(case)
    if args.evaluate:
        evaluate(case,proof)
    else:
        subprocess.run(['bash','net01/ros-python.sh','-m','tools.tb_t98.audit','--evaluate',case],
                       cwd=original.ROOT,check=True)


if __name__=='__main__':
    main()
