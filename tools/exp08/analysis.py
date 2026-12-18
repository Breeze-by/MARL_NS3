"""Aggregate released EXP-08 audits. No simulator, solver, raw map or bag access."""
from collections import Counter, defaultdict
from statistics import mean, median

from tools.tb_compare import batch as previous
from tools.tb_compare.batch import REPO, read
from .batch import progress
from .plan import ARMS, check_manifest, metadata


MAPS = dict(d='双环办公室',r='环廊房间',o='错位房间',h='开放厅',x='交叉走廊',
            z='折线挡墙',p='侧龛柱廊',w='宽门房间',s='交错货架',b='单车瓶颈')
LABEL = {k:'F1'+v.upper() for k,v in ARMS.items()}
# The first member is the treatment. All differences below follow this order.
PAIRS = (('E','D'),('F','D'),('F','E'),('B','A'),('C','A'),('C','B'))
LEVELS = ('T95','T98')


def review_attempt(task,plan,slot,journal,progress_row):
    """Use recorded statuses. Never turn non-admission, gaps, or missing maps into 120."""
    name = slot['identity']
    basic = dict(task=task.name,stage=plan['stage'],index=slot['index'],block=slot['block'],
                 map=slot['reference'],physics_seed=slot['physics_seed'],network_seed=slot['network_seed'],
                 arm=slot['arm'],configuration=LABEL[slot['arm']],assignment=slot['assignment_variant'],
                 coordination=slot['coordination_variant'],identity=name,session=slot['session'],
                 eligible=False,strict=False,status='UNRUN',T95_s=None,T98_s=None)
    if not journal:
        return basic, None
    state = journal[-1]['state']
    if state not in ('STOPPED_WITH_CLOSURE','QUALIFIED_WINDOW','UNQUALIFIED_PRESERVED'):
        raise RuntimeError(f'{name}: missing final journal state; do not read active outputs')
    host, = [e for e in journal if e['state']=='HOST_EXITED']
    result_path = task/name/'result.json'
    result = read(result_path) if result_path.exists() else {}
    start = next(e for e in journal if e['state']=='ADMITTED')
    basic.update(status='AUDIT_MISSING',original_state=state,admitted_utc=start['utc'],
                 host_exit=host['returncode'],observer_exit=host['observer_returncode'],
                 native_observer_exit=host['native_observer_returncode'],end_reason=result.get('end_reason'),
                 error=result.get('error') or journal[-1].get('error'),smoke_started=result.get('smoke_started'),
                 duration_s=result.get('sim_elapsed') if result.get('smoke_started') else None,
                 result=str(result_path.relative_to(REPO)), proof=journal[-1].get('proof'))
    audit_path = task/'audit'/f'{name}.json'
    if not audit_path.exists():
        if not result:
            basic['status']='MISSING_RUN_EVIDENCE'
        elif result['smoke_started'] is False and result.get('autonomy_start_sim') is None:
            basic['status']='STARTUP_FAILURE'
        elif result.get('hazard') or result.get('error') or state=='UNQUALIFIED_PRESERVED':
            basic['status']='INTERRUPTED_OR_UNQUALIFIED'
        return basic,None
    row = read(audit_path)
    if (row['case']!=name or row['exp08']!=metadata(plan,slot) or row['session']!=slot['session']
            or row['coordination_variant']!=slot['coordination_variant']
            or row['variant']!=slot['assignment_variant'] or row['reference']!=slot['reference']
            or any(row['fixed_seeds'][k]!=slot[k] for k in ('physics_seed','network_seed'))):
        raise ValueError(f'{name}: audit and schedule disagree')
    contact, coverage, totals = row['contact'],row['coverage'],row['totals']
    if progress_row is not None and progress_row['state']=='AUDITED':
        if (progress_row['session']!=row['session'] or progress_row['identity']!=name
                or progress_row['audit']!=str(audit_path.relative_to(REPO))
                or any(progress_row[k]!=coverage[k] for k in ('T95_s','T98_s','status'))
                or not row['observed_window_qualified'] or row['positive_contact']
                or row['passage']['violations']):
            raise ValueError(f'{name}: contradictory final status or trigger')
        basic['eligible']=True
    status = ('UNQUALIFIED' if not basic['eligible'] else
              'REACHED' if coverage['T98_s'] is not None else 'NOT_REACHED')
    if coverage['status']=='missing_data':
        status = 'MISSING_DATA'
    actions=row['actions'].values()
    end=row['actual_window']['end']
    basic.update(status=status,observed_status=coverage['status'],T95_s=coverage['T95_s'],T98_s=coverage['T98_s'],
                 audit=str(audit_path.relative_to(REPO)),strict=bool(basic['eligible'] and
                   contact['native_qualified'] and contact['ros_qualified']),
                 ros_monitor=contact['ros_qualified'],native_monitor=contact['native_qualified'],
                 positive_contact=row['positive_contact'],raw_ros_contacts=row['raw_ros_contacts'],
                 native_contacts=contact['native'],first_map=coverage['t95'],completion_map=coverage['t98'],
                 decisions=totals['decisions'],selected=totals.get('selected',0),kept=totals.get('keep',0),
                 wait=totals.get('wait',0),stalled_wait=row['wait_by_condition'].get('stalled_wait',0),
                 requested=totals.get('requested',0),accepted=totals.get('accepted',0),
                 canceled=sum(a.get('raw_status')==5 and a['terminal_g']<=end for a in actions),
                 aborted=sum(a.get('raw_status')==6 and a['terminal_g']<=end for a in actions),
                 cleanup_canceled=sum(a.get('raw_status')==5 and a['terminal_g']>end for a in actions),
                 progress_cancellations=len(row['progress_canceled']),
                 open_at_cutoff=sum(a.get('terminal_g',float('inf'))>end
                                    for a in actions if a.get('accepted') is True))
    p = row['passage']
    if p['mode']!='C0':
        v = p['visits']
        w = p['waits']
        basic.update(violations=p['violations'],solves=len(p['solves']),
                     interference=len(p['interference']),
                     blocked_reasons=dict(Counter(e['reason'] for e in p['blocked'])),
                     gate_rejections=dict(Counter(s['rejection'] for s in p['solves'] if s['rejection'])),
                     solved=sum(bool(s['order']) for s in p['solves']),
                     solve_timeouts=sum(s['reason']=='wall_timeout' for s in p['solves']),
                     solver_wall_ms=sum(s['elapsed_wall_s']*1000 for s in p['solves']),
                     clear_dispatches=p['clear_dispatches'],deferred=p['intent_counts'].get('defer',0),
                     changed_dispatches=p['changed_dispatches'], queued=len(w),
                     granted_after_wait=sum(s['outcome']=='granted' for s in w),
                     withdrawn=sum(s['outcome']=='withdrawn' for s in w),
                     censored_waits=sum(s['outcome']=='censored' for s in w),
                     wait_s=sum(s['wait_s'] for s in w), visits=len(v), confirmed_visits=sum(s['strict'] for s in v),
                     recoveries=sum(s['continuations'] for s in v), releases=sum(s['release_g'] is not None for s in v),
                     physical_crossings=sum(s['crossed'] for s in v),strict_handoffs=p['strict_handoffs'],
                     outstanding=len(p['retained_leases']),occupied_s=sum(s['occupancy']['occupied_s'] for s in v),
                     cooccupied_s=sum(s['occupancy']['cooccupied_s'] for s in v))
    return basic, row


def collect(task):
    plan = check_manifest(task,read(task/'plan.json'))
    journal = defaultdict(list)
    if (task/'execution.jsonl').exists():
        for row in previous.lines(task/'execution.jsonl'):
            journal[row['slot']].append(row)
    done = {row['identity']:row for row in progress(task)}
    attempts, final = [], []
    details = {name:[] for name in ('requests','solves','waits','visits','handoffs','blocked','interference','dependencies')}
    for scheduled in plan['slots']:
        current = previous.active_slot(task,scheduled)
        cases = [scheduled,current] if scheduled!=current else [current]
        for slot in cases:
            name = slot['identity']
            row,data = review_attempt(task,plan,slot,journal.pop(name,[]),done.pop(name,None))
            row.update(planned_id=scheduled['identity'],superseded=slot!=current)
            if not row['superseded']:
                final.append(row)
            if row['status']!='UNRUN':
                attempts.append(row)
            if data:
                address = dict(identity=name,configuration=LABEL[slot['arm']],block=slot['block'],
                               eligible=row['eligible'],strict_window=row['strict'],audit=row['audit'])
                details['requests'].extend(dict(address,uuid=u,**action) for u,action in data['actions'].items())
                for key in details.keys()-{'requests'}:
                    details[key].extend(dict(address,**e) for e in data['passage'].get(key,[]))
    if journal or done:
        raise ValueError(f'Unscheduled execution or progress: {list(journal)+list(done)}')
    return plan,attempts,final,details


def outcome(r,k):
    return r[k+'_s'] is not None


def grouped(rows):
    groups = defaultdict(dict)
    for r in rows:
        groups[r['block']][r['arm']] = r
    return groups


def scopes(rows):
    maps = tuple(dict.fromkeys(r['map'] for r in rows))
    yield 'all',rows
    if len(maps)>1:
        for m in maps:
            yield m,[r for r in rows if r['map']==m]
        for m in maps:
            yield 'omit_'+m,[r for r in rows if r['map']!=m]


def arm_summary(rows):
    out = []
    for scope,items in scopes(rows):
        if scope.startswith('omit_'):
            continue
        for arm in ARMS:
            scheduled = [r for r in items if r['arm']==arm]
            if not scheduled:
                continue
            selected = [r for r in scheduled if r['eligible']]
            dual = [r for r in selected if r['strict']]
            row = dict(scope=scope,configuration=LABEL[arm],arm=arm,scheduled=len(scheduled),
                       eligible=len(selected),strict=len(dual),unusable=len(scheduled)-len(selected),
                       status_counts=dict(Counter(r['status'] for r in scheduled)),
                       exposure_s=sum(s['duration_s'] for s in selected))
            for level in LEVELS:
                hits = sum(outcome(r,level) for r in selected)
                row[level+'_hits']=hits
                row[level+'_strict_hits']=sum(outcome(r,level) for r in dual)
                row[level+'_rate']=hits/len(selected) if selected else None
            for key in ('wait','stalled_wait','progress_cancellations','requested','accepted'):
                row[key]=sum(r[key] for r in selected)
            if arm not in ('A','D'):
                for key in ('solves','changed_dispatches','strict_handoffs'):
                    row[key+'_windows']=sum(bool(r[key]) for r in selected)
                    row[key+'_strict_windows']=sum(bool(r[key]) for r in dual)
                for key in ('solves','solved','solve_timeouts','solver_wall_ms','changed_dispatches',
                            'clear_dispatches','deferred','queued','granted_after_wait','withdrawn',
                            'censored_waits','wait_s','recoveries','confirmed_visits','strict_handoffs',
                            'occupied_s','cooccupied_s'):
                    row[key]=sum(r[key] for r in selected)
            out.append(row)
    return out


def pair_records(rows):
    pairs = []
    for block,table in grouped(rows).items():
        for left,right in PAIRS:
            if left not in table or right not in table:
                continue
            a,b = table[left],table[right]
            trio = 'ABC' if left in 'ABC' else 'DEF'
            def valid(keys,field='eligible'):
                return all(k in table and table[k][field] for k in keys)
            row=dict(block=block,map=a['map'],physics_seed=a['physics_seed'],
                     assignment=a['assignment'],treatment=left,reference=right,
                     contrast=LABEL[left]+'-'+LABEL[right],first=a['identity'],second=b['identity'],
                     paired=valid((left,right)),common3=valid(trio),common6=valid(ARMS),
                     strict_pair=valid((left,right),'strict'),strict3=valid(trio,'strict'),
                     strict6=valid(ARMS,'strict'))
            for k in LEVELS:
                x,y = a[k+'_s'],b[k+'_s']
                row[k+'_first_s'],row[k+'_second_s'] = x,y
                row[k+'_outcome'] = (None if not row['paired'] else
                    'both' if x is not None and y is not None else 'first_only' if x is not None
                    else 'second_only' if y is not None else 'neither')
                row[k+'_delta_s'] = round(x-y,9) if row[k+'_outcome']=='both' else None
            pairs.append(row)
    return pairs


def effects(pairs):
    """Only jointly reached trials contribute paired timing differences."""
    out = []
    for scope,items in scopes(pairs):
        for left,right in PAIRS:
            values = [r for r in items if (r['treatment'],r['reference'])==(left,right)]
            if not values:
                continue
            for sample in ('common3','paired','common6','strict_pair','strict3','strict6'):
                selected = [r for r in values if r[sample]]
                for level in LEVELS:
                    counts = Counter(r[level+'_outcome'] for r in selected)
                    d = [r[level+'_delta_s'] for r in selected if r[level+'_delta_s'] is not None]
                    out.append(dict(scope=scope,sample=sample,level=level,contrast=values[0]['contrast'],
                                    n=len(selected), both=counts['both'],first_only=counts['first_only'],
                                    second_only=counts['second_only'],neither=counts['neither'],
                                    delta_rate=(counts['first_only']-counts['second_only'])/len(selected)
                                    if selected else None, paired_times=len(d),
                                    mean_delta_s=mean(d) if d else None,median_delta_s=median(d) if d else None,
                                    faster=sum(x<0 for x in d),tied=d.count(0),slower=sum(x>0 for x in d)))
    return out


def interactions(rows):
    """A2 minus A1 in each C-vs-C0 paired difference on common six-arm blocks."""
    paired = []
    for block,table in grouped(rows).items():
        if not all(a in table and table[a]['eligible'] for a in ARMS):
            continue
        for left,right in (('E','B'),('F','C')):
            for k in LEVELS:
                x,y,u,v=(table[a][k+'_s'] for a in (left,'D',right,'A'))
                paired.append(dict(block=block,map=table[left]['map'],contrast=LABEL[left][-2:]+'-C0',
                                   level=k, strict6=all(table[a]['strict'] for a in ARMS),
                                   delta_success=int(x is not None)-int(y is not None)
                                                -int(u is not None)+int(v is not None),
                                   delta_s=round((x-y)-(u-v),9) if None not in (x,y,u,v) else None))
    summary = []
    for scope,items in scopes(paired):
        for strict in (False,True):
            for c in ('C1-C0','C2-C0'):
                for level in LEVELS:
                    values = [r for r in items if r['contrast']==c and r['level']==level
                              and (not strict or r['strict6'])]
                    if not values:
                        continue
                    delta = [r['delta_s'] for r in values if r['delta_s'] is not None]
                    summary.append(dict(scope=scope,contrast=c,level=level,
                                        sample='strict6' if strict else 'common6',n=len(values),
                                        delta_rate=mean(r['delta_success'] for r in values),paired_times=len(delta),
                                        median_delta_s=median(delta) if delta else None,
                                        mean_delta_s=mean(delta) if delta else None))
    return paired, summary
