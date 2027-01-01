"""Offline only: compare fleet goals (world coordinates) to observed axle centers.

Use the first stationary interval following completion, never the closest point
on a later trajectory. The trial clock tags model-state receipts, not encoder
timestamps. The raw offset column quantifies the nearest sample's time error.
"""
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path
import re
import sys

MS = 1_000_000
TIMING = re.compile(r'Nav2 timing cycles=(\d+) missed=(\d+) host_late=(\d+) max_gap_ns=(\d+) max_work_us=(\d+)')
PLUGINS = dict(anchor='Created global planner plugin GridBased of type rosorin::AnchoredSmac2D',
               approach='Using critic "RotateToGoal" (rosorin::ApproachCritic)',
               checker='Created goal checker : goal_checker of type nav2_controller::StoppedGoalChecker',
               dwb='Created internal controller for rotation shimming: FollowPath of type dwb_core::DWBLocalPlanner')
COLUMNS = ('robot seq kind sent_ns x_m y_m received_ns status terminal_ns duration_s '
           'raw_ns raw_dt_ms raw_error_m raw_speed_mps settled evidence settle_start_ns '
           'settled_ns settle_delay_ms settled_x_m settled_y_m error_m within_10cm').split()


def timing(out):
    cycles = []
    counts = dict.fromkeys(PLUGINS, 0)
    logs = 0
    for i in (1,2,3):
        path = out/f'tb{i}.log'
        if not path.exists():
            continue
        text = path.read_text()
        logs += 1
        for key, plugin in PLUGINS.items():
            counts[key] += plugin in text
        cycles.extend(tuple(map(int, row)) for row in TIMING.findall(text))
    return dict(cycles=sum(r[0] for r in cycles), missed=sum(r[1] for r in cycles),
                host_late=sum(r[2] for r in cycles),
                max_gap_ms=max((r[3]/1e6 for r in cycles), default=None),
                max_work_ms=max((r[4]/1000 for r in cycles), default=None),
                timing_reports=len(cycles), vehicle_logs=logs, plugins_verified=all(n==3 for n in counts.values()),
                **{key+'_cars':n for key,n in counts.items()})


def stationary(row, stamps, track, limit):
    t = row['terminal_ns']
    idx = bisect_left(stamps, t)
    car = row['robot']-1
    goal = row['x_m'],row['y_m']
    raw = min(stamps[max(0,idx-1):idx+1], key=lambda s:abs(s-t), default=None)
    if raw is not None and abs(raw-t)<=60*MS and raw<limit:
        x,y,_,v = track[raw][car]
        row.update(raw_ns=raw, raw_dt_ms=(raw-t)/MS, raw_error_m=math.dist((x,y),goal), raw_speed_mps=v)
    row.update(settled=False, evidence='no_track' if not track else 'short_window')
    if limit - t < 100*MS:
        row['evidence']='interrupted'
        return
    prev = None
    stable = None
    for k in range(idx,len(stamps)):
        stamp = stamps[k]
        if stamp>=limit or stamp-t>600*MS:
            break
        if stamp-(prev if prev is not None else t)>60*MS:
            row['evidence']='gap'
            return
        x,y,yaw,v = track[stamp][car]
        if prev is not None:
            last = track[prev][car]
            omega = abs(math.remainder(yaw-last[2],2*math.pi))*1e9/(stamp-prev)
            if v<=.015 and last[3]<=.015 and omega<=.10:
                if stable is None:
                    stable=prev
                if stamp-stable>=100*MS:
                    error = math.dist((x,y), goal)
                    row.update(settled=True, evidence='stopped', settle_start_ns=stable, settled_ns=stamp,
                               settle_delay_ms=(stamp-t)/MS, settled_x_m=x, settled_y_m=y,
                               error_m=error, within_10cm=error<=.10)
                    return
            else:
                if v>.05 or math.dist((x,y),track[stamps[idx]][car][:2])>.02:
                    row['evidence']='moving'
                    return
                row['evidence']='not_settled'
                stable = None
        prev = stamp


def measure(out):
    out = Path(out)
    stats = timing(out)
    trial_path = out/'trial.json'
    trial = json.loads(trial_path.read_text()) if trial_path.exists() else {}
    # Preserve old trials. An independent capture, even an empty one,
    # must not silently borrow samples from the dispatcher's event loop.
    path = out/'physical.json'
    if not path.exists():
        path = out/'track.json'
    track = dict(json.loads(path.read_text())) if path.exists() else {}
    stamps = sorted(track)
    sent, receipt, terminal, retreats = {}, {}, {}, set()
    transitions = {}
    for t,i,event,*args in trial.get('events',[]):
        if event in ('sent','goal','succeeded','canceled','aborted','rejected','refused'):
            number = args[0]['seq'] if event=='goal' else args[0]
            transitions.setdefault(i, []).append((t,number))
        if event=='sent':
            seq,x,y = args[:3]
            sent[i,seq] = dict(robot=i,seq=seq,kind='goal',sent_ns=t,x_m=x,y_m=y)
        elif event=='goal' and args[0]['type'] not in ('spin','rotate'):
            receipt[i,args[0]['seq']] = t
        elif event in ('succeeded','canceled','aborted','rejected','refused'):
            terminal[i,args[0]] = t,event
        elif event=='retreat':
            retreats.add((i,args[0]))
    rows = []
    for (i,seq), row in sent.items():
        if (i,seq) in retreats:
            row['kind']='retreat'
        row['received_ns'] = receipt.get((i,seq))
        car = trial['cars'][str(i)]
        missing = 'unknown_terminal' if row['received_ns'] is not None else 'not_received'
        if car['seq']==seq and car['status']=='rejected':
            missing='rejected'
        t,status = terminal.get((i,seq),(None,missing))
        row.update(status=status, terminal_ns=t, duration_s=(t-row['sent_ns'])/1e9 if t is not None else None)
        if status=='succeeded':
            limit = min([trial['end']] + [s for s,n in transitions[i] if s>=t and n!=seq])
            stationary(row,stamps,track,limit)
        rows.append(row)
    with (out/'arrivals.csv').open('w',newline='') as stream:
        writer = csv.DictWriter(stream, COLUMNS,lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    successes = [row for row in rows if row['status']=='succeeded']
    measured = [r['error_m'] for r in successes if r['settled']]
    returned = [r for r in successes if r['kind']=='retreat']
    settled_retreats = [r['error_m'] for r in returned if r['settled']]
    return dict(goals=len(rows), successes=len(successes), settled=len(measured),
                unmeasured=len(successes)-len(measured), within_10cm=sum(e<=.10 for e in measured),
                max_error_m=max(measured,default=None), raw_max_error_m=max(
                    (r['raw_error_m'] for r in successes if 'raw_error_m' in r),default=None),
                canceled=sum(r['status']=='canceled' for r in rows),
                aborted=sum(r['status']=='aborted' for r in rows),
                retreats=sum(r['kind']=='retreat' for r in rows),
                retreat_successes=len(returned),retreat_settled=len(settled_retreats),
                retreat_within_10cm=sum(e<=.10 for e in settled_retreats),
                retreat_max_error_m=max(settled_retreats, default=None),
                trial_present=bool(trial), track_source=path.name if path.exists() else None,
                track_samples=len(stamps), **stats)


if __name__=='__main__':
    for name in sys.argv[1:]:
        print(name, json.dumps(measure(name)))
