"""Closed meeting04 runs only. Run ./ros.sh python3 -B -m study.meeting04.score base-1 ...
No mapping scores. Times are relative to the first rotation request.
"""
import csv
import json
from pathlib import Path
import re
import sys

from nav import campaign_arrival, campaign_traffic
from nav.pace.report import summarize
from study.campaign03 import encounter_audit as encounter

HERE = Path(__file__).resolve().parent
NS = 10**9
EXPECTED = {'observer', 'gazebo'} | {f'{s}{i}' for s in ('tb', 'gate', 'deskew') for i in (1,2,3)}


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def return_times(events, rows, start, end):
    """Keep dispatch, Nav2 result, physical standstill and HQ confirmation separate."""
    orders = [(i,seq) for t,i,k,*a in events if k=='crossing_goal' and a[1]=='return'
              for seq in [a[0]]]
    elapsed = lambda t: (int(t)-start)/NS if t and start else None
    arrivals = {(int(r['robot']), int(r['seq'])):r for r in rows}
    result = []
    for i,seq in orders:
        row = arrivals.get((i,seq), {})
        terminal = row.get('terminal_ns') if row.get('status')=='succeeded' else None
        confirmed = next((t for t,j,k,*a in events if j==i and k=='position_confirmed'
                          and a[:2]==[seq,'return'] and terminal and int(terminal)<=t<=end),None)
        result.append(dict(robot=i,seq=seq,status=row.get('status'),
                           sent_s=elapsed(row.get('sent_ns')), received_s=elapsed(row.get('received_ns')),
                           success_s=elapsed(terminal), settled_s=elapsed(row.get('settled_ns')),
                           confirmed_s=elapsed(confirmed), evidence=row.get('evidence'),
                           error_m=float(row['error_m']) if row.get('error_m') else None))
    last = result[-1] if result else {}
    finished = next((t for t,_,k,*_ in events if k=='challenge_end' and t<=end), None)
    done = elapsed(finished)
    success, settled = last.get('success_s'), last.get('settled_s')
    acknowledged = last.get('confirmed_s')
    return dict(return_attempts=result, return_success_s=success, return_settled_s=settled,
                return_error_m=last.get('error_m'), return_confirmed_s=acknowledged,
                challenge_end_s=done, task_confirmed=done is not None and acknowledged is not None
                and done>=acknowledged, return_success_120=success is not None and success<=120,
                return_settled_120=settled is not None and settled<=120)


def partial_clear(track, trial):
    # A missing radio ledger or exit record invalidates B6 qualification,
    # but do not discard an observed crossing in a partial trace.
    start,end = trial.get('start'),trial.get('end')
    if not track or not start or not end:
        return {}
    first, reentered = {}, set()
    for t, poses in track:
        if start<=t<=end:
            for i, across in ((1,encounter.extent(poses[0])[0]>encounter.EAST),
                              (3,encounter.extent(poses[2])[1]<encounter.WEST)):
                if across:
                    first.setdefault(i,t)
                elif i in first:
                    reentered.add(i)
    cutoff = start+120*NS
    return dict(first_full_cross_east_ns=first.get(1), third_full_cross_west_ns=first.get(3),
                dual_clear_elapsed_s=(max(first.values())-start)/NS if len(first)==2 else None,
                reentered=sorted(reentered),
                cutoff_120=encounter.sample(track,trial['events'],cutoff) if cutoff<=end else None)


def audit(slot):
    if not re.fullmatch(r'[A-Za-z0-9]+-[0-9]+',slot):
        raise ValueError('Expected a meeting04 batch ID')
    out = HERE/slot
    marker = HERE/(slot+'.exit')
    if not marker.exists():
        print(slot,'no final exit record, skipped')
        return
    if not out.exists():
        out.mkdir()  # The launcher itself can fail before creating a work directory.
    if out.resolve()!=out or any((out/name).is_symlink() for name in
            ('result.json','arrivals.csv','challenge-audit.json','traffic.json','pace.json')):
        raise ValueError(f'Unexpected output link in {slot}')
    errors = {}

    def record(label, function):
        try:
            return function()
        except (OSError, ValueError, KeyError, IndexError, TypeError, csv.Error) as exc:
            errors[label] = str(exc)
            return {}

    def read(name):
        return record(name, lambda:json.loads((out/name).read_text()))

    code = int(marker.read_text())
    order,trial,exits = read('order.json'),read('trial.json'),read('exit.json')
    start,end = trial.get('start'),trial.get('end')
    events = trial.get('events',[])
    cars = trial.get('cars',{})
    arrivals = record('arrival',lambda:campaign_arrival.measure(out))
    if arrivals:
        with (out/'arrivals.csv').open() as f:
            rows = list(csv.DictReader(f))
    else:
        rows = []
        with (out/'arrivals.csv').open('w',newline='') as f:
            csv.writer(f).writerow(campaign_arrival.COLUMNS)
    traffic = record('traffic',lambda:campaign_traffic.measure(out))
    if not traffic.get('available'):
        save(out/'traffic.json',dict(available=False,details=traffic,error=errors.get('traffic')))
    audit = record('encounter',lambda:encounter.measure(out))
    complete = bool(audit)
    if not complete:
        track = read('physical.json')
        audit = record('partial',lambda:partial_clear(track,trial))
        audit.update(available=False,reason=errors['encounter'],start_ns=start,end_ns=end,
                     process_exit=exits,radio=record('radio',lambda:encounter.radio_report(out)))
        save(out/'challenge-audit.json',audit)
    radio = audit.get('radio',{})
    pace = {}
    if start and end and end>start:
        pace = record('pace',lambda:summarize(out,dict(start_ns=start,end_ns=end,wall_s=trial['wall_s'])))
        if pace:
            # The fleet wall timer covers bring-up too. Use the interval in pace.csv.
            pace.pop('observer_rtf')
            save(out/'pace.json',pace)
    logs = [p.read_text() for p in out.glob('tb[123].log')]
    gazebo = out/'gazebo.log'
    faults = {i:c['fault'] for i,c in cars.items() if c.get('fault')}
    contacts = {i:len(c['contacts']) for i,c in cars.items()}
    have_cars = set(cars)=={'1','2','3'}
    checks = dict(
        closed=code==0 and set(exits)==EXPECTED and not any(exits.values()) and len(logs)==3
            and all('process has died' not in log for log in logs)
            and gazebo.exists() and 'Waffle server stop published' in gazebo.read_text(),
        observers=complete and arrivals.get('track_source')=='physical.json'
            and traffic.get('available',False) and traffic.get('start_ns')==start,
        radio=radio.get('backend')=='MR3_NS3_TCP_WIFI' and radio.get('wmm') is True
            and radio.get('matched') is True and radio.get('clean') is True and radio.get('native',0)>0
            and traffic.get('ledger_ok') is True,
        controllers=arrivals.get('plugins_verified',False) and arrivals.get('cycles',0)>0,
        contacts=have_cars and not any(contacts.values()) and all(c['frames']>0 for c in cars.values()),
        gates=have_cars and not faults,
        latched=have_cars and all(c['drive'] and c['drive'][14] and max(map(abs,c['drive'][5:13]))<.01
                                and c['status'] not in ('pending','active') for c in cars.values()),
        clock=bool(pace))
    qualified = all(checks.values()) and not errors
    timings = return_times(events,rows,start,end)
    clear = audit.get('dual_clear_elapsed_s')
    within = None if not complete else audit['dual_clear_within_120']
    cleared = qualified and clear is not None and not audit.get('reentered')
    confirmed = cleared and timings['task_confirmed']
    def elapsed(key):
        return (audit[key]-start)/NS if audit.get(key) is not None and start else None
    result = dict(id=slot,code=code,order=order,reason=trial.get('reason'),process_exit=exits,
                  qualified=qualified,checks=checks,errors=errors,gate_faults=faults,contacts=contacts,
                  start_ns=start,end_ns=end,duration_s=(end-start)/NS if start and end else None,
                  east_s=elapsed('first_full_cross_east_ns'),west_s=elapsed('third_full_cross_west_ns'),
                  dual_clear_elapsed_s=clear,reentered=audit.get('reentered'),cutoff_120=audit.get('cutoff_120'),
                  dual_clear_within_120=within,validated_clear_120=bool(cleared and within),
                  confirmed_clear=confirmed,confirmed_clear_120=bool(confirmed and within),
                  all_successes_10cm=bool(arrivals.get('successes') and
                                          arrivals['within_10cm']==arrivals['successes']),
                  timely=bool(arrivals.get('cycles') and not arrivals['missed'] and not arrivals['host_late']),
                  radio=radio,traffic=traffic,pace=pace,**timings,**arrivals)
    save(out/'result.json',result)
    print(slot, {k:result.get(k) for k in ('qualified','reason','dual_clear_elapsed_s','task_confirmed',
           'return_success_s','return_settled_s','goals','successes','within_10cm','missed','host_late')},
           errors,flush=True)
    return result


if __name__=='__main__':
    for slot in sys.argv[1:]:
        audit(slot)
