"""Read-only step-level FIFO counterfactual for global and per-channel orders.

Keep the recorded arrival batches fixed. All channels, including supervision,
participate in the global prefix. Only autonomous business frames contribute
to the sample. Polling and processing delays are not FIFO savings.
"""
import argparse
import json
from statistics import fmean

from tools.tb_sync.inputs import ROOT, START, read


def seconds(values):
    ordered = sorted(values)
    return dict(mean_s=fmean(values)/1e9,p95_s=ordered[(95*len(values)-1)//100]/1e9,
                max_s=ordered[-1]/1e9)


def measure(frames,end):
    latest = [0]*4
    blocked,observed,residual = [],[],[]
    supervision_extra = late = 0
    for i,row in enumerate(frames,1):
        ch,step = row['tcp_channel'],row['wifi_step_ns']
        latest[ch] = max(latest[ch],step)
        if i!=row['sequence']:
            raise ValueError('Expected original capture order')
        if not ch or not START<=row['capture_sim_ns']<end:
            continue
        global_step = max(latest)
        blocked.append(global_step-latest[ch])
        supervision_extra += latest[0]>max(latest[1:])
        release = row['release_sim_ns']
        if release>=end:
            late += 1
            continue
        if release<global_step:
            raise ValueError(f'Release precedes global FIFO at {i}')
        observed.append(release-step)
        residual.append(release-global_step)
    n = sum(dt>0 for dt in blocked)
    return dict(business=len(blocked),blocked=n,fraction=n/len(blocked),
                supervision_extends_global=supervision_extra,step_difference=seconds(blocked),
                released_outside_window=late,observed_release_minus_step=seconds(observed),
                observed_release_minus_global=seconds(residual))


def channel_measure(frames,end):
    """Check every open-ingress release. Drain can advance ns-3 beyond frozen G."""
    latest = [0]*4
    counts = {key:dict(in_window=0,earlier_than_global=0,drain=0)
              for key in ('business','supervision')}
    for i,row in enumerate(frames,1):
        if i!=row['sequence']:
            raise ValueError('Expected original capture order')
        ch = row['tcp_channel']
        latest[ch] = max(latest[ch],row['wifi_step_ns'])
        group = counts['business' if ch else 'supervision']
        if row['release_phase']=='closing_drain':
            group['drain'] += 1
            continue
        release = row['release_sim_ns']
        if row['release_phase']!='open_ingress' or release<latest[ch]:
            raise ValueError(f'Invalid channel FIFO release at {i}')
        if START<=row['capture_sim_ns']<=release<end:
            group['in_window'] += 1
            group['earlier_than_global'] += release<max(latest)
    return counts


def report(task):
    order = ROOT/'local-runs'/task
    plan = json.loads((order/'plan.json').read_bytes())
    slot, = plan['slots']
    case = order/slot['identity']
    end = json.loads((case/'t98-online.json').read_bytes())['bound_sim_ns']
    config = json.loads((case/'wifi/worker.json').read_bytes())['config']
    if config!=plan['tb_wifi']:
        raise ValueError(f'{task}: worker profile differs from order')
    evaluate = {None:measure,'channel-fifo-v1':channel_measure}[config.get('release')]
    frames = json.loads(read(case/'ros-delay-queue.json'))['frames']
    print(json.dumps(dict(task=task,mode=config['mode'],**evaluate(frames,end))))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tasks',nargs='*',default=['tbwi2301','tbwi2302','tbwi2303'],
                        help='Completed Wi-Fi order names under local-runs/')
    for name in parser.parse_args().tasks:
        report(name)
