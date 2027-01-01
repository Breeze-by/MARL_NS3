"""Offline three-map comparison. Deltas are ROSOrin minus Waffle in simulation units."""
import csv
import fcntl
import json
import re
from pathlib import Path
import subprocess
import sys


HERE = Path(__file__).resolve().parent
OUT = HERE / 'paired30'
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO as ROOT
sys.path.insert(0, str(ROOT))
from tools.tb_rate.report import inspect, read
from tools.tb_rate.budget import write


def last_valid(task):
    """Only needed for a qualified full window without T98. Runs in ROS."""
    from tools.tb_t98.thresholds import START_NS, BUDGET_NS, load_ready_reference, measure_cdr
    case = read(task/'plan.json')['slots'][0]['identity']
    ref = load_ready_reference(read(task/'ready'/f'{case}.json'), task.parents[1])
    capture = task/case/'central-map-capture'
    for frame in reversed(read(capture/'index.json')['samples']):
        stamp = frame['capture_node_sim_ns']
        if stamp <= START_NS+BUDGET_NS:
            sample = measure_cdr((capture/frame['cdr_file']).read_bytes(), ref)
            if sample['map_quality_valid']:
                return sample['coverage']
            if stamp <= START_NS:
                break
    raise ValueError(f'{task.name}: missing qualified coverage')


def closed(task, spec):
    plan = read(task/'plan.json')
    slot, = plan['slots']
    case = slot['identity']
    platform = 'ROSOrin' if 'rosorin' in plan else 'Waffle'
    if (case, slot['physics_seed'], slot['session'], platform, plan['decision_period_s']) != (
            spec['case'], int(spec['seed']), int(spec['session']), spec['platform'], 1):
        raise ValueError(f'{task.name}: order differs from schedule')
    result, _, _ = inspect(task, dict(spec, period_ms=1000))
    row = dict(spec)
    for key in ('execution_state','state','communication','qualified','outcome','rate_status',
                'end_reason','error','review_reason','clock_fault','gate_fault','motion_faults',
                'positive_contact','ros_qualified','native_qualified','applied','accepted',
                'host_overrun','late_clock','late_ack','window_s','T95_s','T98_s'):
        row[key] = result.get(key)
    row['timely'] = row['qualified'] and row['rate_status'] == 'within_budget'
    # Missing closure only permits inspection of the outer receipts.
    if result['evidence'] == 'outer_only':
        return row
    log = task/case/'launch.log'
    if log.is_file():
        text = log.read_text(errors='replace')
        row['controller_warnings'] = text.count('.controller_server]: Control loop missed its desired rate')
        row['control_actions'] = text.count('.controller_server]: Received a goal, begin computing control effort.')
        stats = re.findall(r'Nav2 timing cycles=(\d+) missed=(\d+) host_late=(\d+) max_gap_ns=(\d+) max_work_us=(\d+)', text)
        row['reported_actions'] = len(stats)
        if stats:
            cycles, missed, slow, gap, work = zip(*(map(int, line) for line in stats))
            row.update(control_cycles=sum(cycles), control_missed=sum(missed),
                       work_ge_50ms=sum(slow), max_control_gap_sim_ms=max(gap)/1e6,
                       max_control_work_host_ms=max(work)/1000)
    if row['qualified']:
        audit = read(task/'audit'/f'{case}.json')
        row['motion_m'] = audit['totals']['motion_m']
        hit = audit['coverage']['t98']
        row['coverage'] = hit['coverage'] if hit else float(subprocess.check_output(
            ['./ros.sh', 'python3', '-B', '-m', 'study.paired_results', '--coverage', task.name],
            cwd=HERE.parent, text=True))
        row['restricted_T98_s'] = row['T98_s'] if hit else 120.
    return row


def result_for(spec):
    task = ROOT/'local-runs'/spec['task']
    pending = dict(spec, outcome='pending')
    if not (task/'batch.lock').is_file():
        return pending
    with (task/'batch.lock').open() as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return dict(spec, outcome='busy')
        journal = task/'execution.jsonl'
        if not journal.is_file():
            return pending
        events = journal.read_text().splitlines()
        if not events:
            return pending
        final = json.loads(events[-1])
        if final['state'] not in ('STOPPED_WITH_CLOSURE','QUALIFIED_WINDOW','UNQUALIFIED_PRESERVED'):
            return dict(spec, outcome='incomplete', execution_state=final['state'],
                        error=final.get('error'))
        return closed(task, spec)


def pairs(rows):
    blocks = {}
    for row in rows:
        pair = blocks.setdefault((row['case'], row['seed']), {})
        if row['platform'] in pair:
            raise ValueError(f'Duplicate pairing at {row["task"]}')
        pair[row['platform']] = row
    for (case,seed), pair in blocks.items():
        a, b = pair.get('ROSOrin',{}), pair.get('Waffle',{})
        ok = bool(a.get('qualified') and b.get('qualified'))
        data = dict(case=case,seed=seed,qualified_pair=ok,
                    timely_pair=ok and a['timely'] and b['timely'],
                    hit_pair=ok and a['outcome']==b['outcome']=='reached')
        for platform,row in pair.items():
            for k in ('task','outcome','rate_status','T95_s','T98_s','coverage','motion_m','controller_warnings'):
                data[f'{platform}_{k}'] = row.get(k)
        for k in ('T95_s','T98_s','restricted_T98_s','motion_m'):
            data[f'delta_{k}'] = a[k]-b[k] if ok and a.get(k) is not None and b.get(k) is not None else None
        yield data


if __name__ == '__main__':
    if sys.argv[1:2] == ['--coverage']:
        print(last_valid(Path('/mnt/local-runs')/sys.argv[2]))
    else:
        with (OUT/'schedule.csv').open() as stream:
            rows = [result_for(spec) for spec in csv.DictReader(stream)]
        write(OUT/'results.csv', rows)
        write(OUT/'pairs.csv', list(pairs(rows)))
