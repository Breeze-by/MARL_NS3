#!/usr/bin/python3 -B
"""Offline, read-only comparison of closed jobs listed in the local schedule."""
import csv
import fcntl
from collections import defaultdict
from functools import lru_cache
from statistics import fmean
import json
from pathlib import Path
import sys
import time
import subprocess

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
sys.path.insert(0, str(REPO))
from tools.tb_comm.metrics import measure
from tools.tb_comm.summarize import classify, VALID
from tools.tb_rate.report import inspect, read

STATES = dict(closure_missing='缺闭合证明', exit_failure='退出异常', goal_deadline='目标超期',
              slot_gate='时钟屏障', clock_failure='时钟异常', protection='保护停止',
              pacing_failure='节拍失败', engineering_error='工程失败', missing_data='缺数据',
              engineering_failure='工程失败', startup_failure='启动失败', unverified='未通过审计',
              pending='待完成', busy='运行中', no_reference='无匹配对照')


def closed(task, spec, platform):
    plan = read(task/'plan.json')
    slot, = plan['slots']
    case, session = slot['identity'], slot['session']
    wifi = plan.get('tb_wifi', {})
    period = plan['decision_period_s']
    if (case != spec['case'] or int(spec['seed']) != slot['physics_seed']
            or period != float(spec['period_s'])
            or (platform == 'ROSOrin') != ('rosorin' in plan)
            or platform == 'ROSOrin' and session != int(spec['session'])):
        raise ValueError(f'{task.name}: order does not match the comparison schedule')
    if (wifi['mode'] != spec['arm'] or wifi['seed'] != slot['physics_seed']
            or spec['entry']=='tb_light' and plan['tb_light']['profile'] != spec['profile']
            or spec['stage']=='map-delay' and plan['map_delay_ns'] != 10**9*int(spec['condition'][4:])):
        raise ValueError(f'{task.name}: unexpected communication profile')
    with (task/'execution.jsonl').open() as stream:
        final = json.loads(stream.readlines()[-1])
    row = dict(session=session, execution_state=final['state'], mode=wifi.get('mode'),
               wifi_seed=wifi.get('seed'), actual_profile=plan.get('tb_light', {}).get('profile'))
    if final['state'] == 'UNQUALIFIED_PRESERVED':
        # Failed closure permits only the outer receipt, never the case payload.
        return dict(row, qualified=False, outcome='closure_missing', error=final.get('error'))
    if final['state'] not in ('STOPPED_WITH_CLOSURE', 'QUALIFIED_WINDOW'):
        return dict(row, outcome='pending')
    progress = read(task/'progress.jsonl')
    audit = read(task/'audit'/f'{case}.json')
    comm = read(task/'comm-audit'/f'{case}.json')
    if (any(d and (d['case'], d['session']) != (case, session) for d in (audit,comm))
            or progress and (progress['identity'], progress['session']) != (case,session)):
        raise ValueError(f'{task.name}: inconsistent evidence identity')
    row.update(state=progress.get('state'), communication=comm.get('state'),
               positive_contact=audit.get('positive_contact'), end_reason=audit.get('end_reason'))
    if period == 1 and wifi.get('mode') == 'good' and row['actual_profile'] == 'light':
        # Original analysis checks deadlines against both independent clocks.
        result, _, _ = inspect(task)
        for key in ('qualified','outcome','rate_status','error','host_overrun','late_clock','late_ack'):
            row[key] = result.get(key)
    else:
        verified = row['state'] == 'AUDITED' and row['communication'] == 'VERIFIED'
        details = measure(task/case, qualified=verified)
        outcome = classify(audit, details)
        row.update(outcome=outcome, qualified=outcome in VALID,
                   error=details.get('run_error') or details.get('hazard') or comm.get('error')
                   or final.get('error') or progress.get('error'))
    if not row['qualified']:
        return row
    evidence = comm['evidence']
    mr3 = evidence.get('compact', {}).get('wire_mr3_bytes')
    if mr3 is None:
        # Without compression there is no compact audit. Count raw admissions,
        # not decoded payload or radio bytes. Channel zero is supervision.
        end = round(audit['actual_window']['end']*1e9)
        with (task/case/'wifi/txrx.csv').open() as stream:
            records = csv.reader(stream)
            columns = next(records)
            channel, size, stamp = map(columns.index, ('channel','bytes','capture_ns'))
            mr3 = sum(int(f[size]) for f in records if f[channel]!='0' and 20e9<=int(f[stamp])<end)
    tcp = evidence.get('admit_to_tcp_s', {}).get('p95')
    row.update(T95_s=audit['coverage']['T95_s'], T98_s=audit['coverage']['T98_s'],
               motion_m=audit['totals']['motion_m'], decisions=audit['totals']['decisions'],
               window_s=audit['actual_window']['duration'],
               mr3_bytes=mr3,
               tcp_p95_ms=None if tcp is None else 1000*tcp)
    return row


# Only reuse immutable, settled work orders during this watch session.
settled = {}


def evidence(spec, platform):
    name = spec['reference' if platform == 'Waffle' else 'task']
    if not name:
        return dict(outcome='no_reference')
    if name in settled:
        return settled[name]
    task = REPO/'local-runs'/name
    if not (task/'batch.lock').is_file():
        return dict(outcome='pending')
    with (task/'batch.lock').open() as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            return dict(outcome='busy')
        if not (task/'execution.jsonl').is_file():
            return dict(outcome='pending')
        row = closed(task, spec, platform)
        if row.get('qualified') is not None:
            settled[name] = row
        return row


def rows(schedule):
    retests = defaultdict(list)
    for subdir in ('tb-hold-delay','tb-wifi-motion/single','tb-wifi-motion/dual',
                   'tb-traffic/closed','tb-light'):
        with (REPO/'results'/subdir/'attempts.csv').open() as stream:
            for item in csv.DictReader(stream):
                if item['retest_of']:
                    retests[item['retest_of']].append(f"{item['task']}={item['outcome']}")
    for spec in schedule:
        for platform,key in [('Waffle','reference'), ('ROSOrin','task')]:
            row = dict(spec, pair=spec['task'], task=spec[key], platform=platform, session=None)
            row.update(evidence(spec, platform))
            row['historical_retests'] = ' | '.join(retests[row['task']])
            row['status_zh'] = status(row)
            yield row


def status(row):
    if not row.get('qualified'):
        return STATES.get(row.get('rate_status'), STATES.get(row['outcome'], '未合格'))
    if row['outcome'] == 'not_reached_within_budget':
        return '合格未达'
    return {'within_budget':'合格守时','qualified_overrun':'合格超期',
            'timing_incomplete':'合格缺时序'}.get(row.get('rate_status'), '合格达标')


@lru_cache(None)
def font(size, weight):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+weight+'.ttc', size)


STAGES = {'maps':'三图 · 1 秒', 'map-delay':'地图延时', 'single':'单 AP',
          'dual':'双 AP', 'compression':'栅格压缩', 'feedback':'反馈减发'}
CONDITIONS = {'good':'常规', 'map+0':'原样发送', 'map+5':'延时 5 秒',
              'load:240':'同频竞争', 'burst':'短时遮挡', 'dual':'固定接入', 'roam':'切换接入',
              'good-light':'常规 · 减发', 'good-compact':'常规 · 完整',
              'load:240-light':'竞争 · 减发', 'load:240-compact':'竞争 · 完整'}


def groups(data):
    pairs = defaultdict(dict)
    for row in data:
        pairs[row['pair']][row['platform']] = row
    stages = defaultdict(list)
    for pair in pairs.values():
        w, o = pair['Waffle'], pair['ROSOrin']
        stages[w['stage'],w['condition']].append((w,o))
    for (stage,condition), group in stages.items():
        summary = dict(stage=stage, condition=condition, planned=len(group))
        for name, side in zip(('waffle','rosorin'), zip(*group)):
            done = [r for r in side if r.get('qualified') is not None]
            valid = [r for r in done if r['qualified']]
            summary[name+'_done'] = len(done)
            summary[name+'_qualified'] = len(valid)
            summary[name+'_hit'] = sum(r['T98_s'] is not None for r in valid)
            summary[name+'_timely'] = (sum(r.get('rate_status')=='within_budget' for r in valid)
                                       if stage=='maps' else None)
        both = [(w,o) for w,o in group if w.get('qualified') and o.get('qualified')]
        summary['qualified_pairs'] = len(both)
        hits = [(w,o) for w,o in both if w['T98_s'] is not None and o['T98_s'] is not None]
        summary['hit_pairs'] = len(hits)
        for metric in ('T95_s','T98_s','motion_m','mr3_bytes','tcp_p95_ms'):
            values = [o[metric]-w[metric] for w,o in hits
                      if w[metric] is not None and o[metric] is not None]
            summary['delta_'+metric] = fmean(values) if values else None
        yield summary


def draw(data, output):
    width, step = 1750, 58
    canvas = Image.new('RGB',(width,362+step*len(data)),'#eff4f6')
    brush = ImageDraw.Draw(canvas)
    ink, teal = '#14334a','#007867'
    def label(x,y,text,size=21,color=ink,bold=False,anchor='lm'):
        brush.text((x,y),text,font=font(size,'Bold' if bold else 'Regular'),fill=color,anchor=anchor)
    label(35,47,'三图九组  /  ROSOrin 与历史 Waffle 协同探索',34,bold=True)
    total = sum(r['planned'] for r in data)
    finished = sum(r['rosorin_done'] for r in data)
    label(1714,48,f'ROSOrin 已结算   {finished} / {total}',26,teal,True,'rm')
    label(35,102,'各工况均含交叉走廊、折线挡墙、侧龛柱廊，各三个种子。首阶段每 1 仿真秒决策，其余阶段每 5 仿真秒决策。',21)
    brush.rectangle((20,148,width-20,208),fill=ink)
    for x,title in [(36,'阶段'), (202,'工况'), (442,'Waffle'), (658,'ROSOrin'), (827,'完成'), (947,'配对')]:
        label(x,178,title,21,'white',True)
    metrics = [(1152,'ΔT95 秒','T95_s',1),(1281,'ΔT98 秒','T98_s',1),
               (1403,'Δ里程 m','motion_m',1),(1555,'ΔMR3 MB','mr3_bytes',1e6),
               (1710,'ΔP95 ms','tcp_p95_ms',1)]
    for x,title,_,_ in metrics:
        label(x,178,title,20,'white',True,'rm')
    for i,row in enumerate(data):
        y = 208+i*step+step//2
        if i%2==0:
            brush.rectangle((20,y-step//2,width-20,y+step//2),fill='white')
        if i==0 or row['stage']!=data[i-1]['stage']:
            brush.line((20,y-29,width-20,y-29),'#aec7d3',width=2)
        label(36,y,STAGES[row['stage']],21,bold=True)
        label(202,y,CONDITIONS[row['condition']],21)
        for x,name,color in ((442,'waffle','#455d93'),(658,'rosorin',teal)):
            if row[name+'_done']:
                text = f"{row[name+'_qualified']} / {row[name+'_hit']}"
                if row[name+'_timely'] is not None:
                    text += f" / {row[name+'_timely']}"
                label(x,y,text,22,color,True)
            else:
                label(x,y,'待完成',20,'#637a87')
        label(827,y,f"{row['rosorin_done']} / {row['planned']}")
        label(947,y,f"{row['qualified_pairs']} / {row['hit_pairs']}")
        for x,_,field,scale in metrics:
            value = row['delta_'+field]
            label(x,y,'—' if value is None else f'{value/scale:+.2f}',20,ink,anchor='rm')
    y = 208+step*len(data)
    label(35,y+31,'平台列依次为合格数 / 达到 T98 数 / 守时数（仅 1 秒组）。完成为 ROSOrin 已结算 / 计划。配对为双方合格 / 双方达到 T98。历史补测单独列入 CSV。',19)
    label(35,y+75,'Δ 为双方都合格且达到 T98 的同图同种子均值差（ROSOrin 减 Waffle）。未达、缺失及未合格均不填时间。各列仅作描述，横线表示无数据。',19)
    label(35,y+119,'里程为三车合计。MR3 为自主窗口内准入的业务量，含协议头。P95 为每单从 ns-3 准入到 TCP 收件的第 95 百分位。',19)
    canvas.save(output)


def write(name,data):
    with (HERE/name).open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=dict.fromkeys(k for row in data for k in row))
        writer.writeheader()
        writer.writerows(data)


def main():
    with (HERE/'schedule.csv').open() as stream:
        data = list(rows(csv.DictReader(stream)))
    summary = list(groups(data))
    write('results.csv',data)
    write('summary.csv',summary)
    draw(summary,HERE/'results.png')
    for row in summary:
        print(row['stage'],row['condition'],row['rosorin_done'],row['rosorin_qualified'],row['hit_pairs'])


def watch():
    from effects import main as effects
    events = HERE/'events.jsonl'
    previous = None
    while True:
        version = events.stat().st_size if events.exists() else 0
        active = subprocess.run(['systemctl','--user','is-active','--quiet','rosorin-study']).returncode == 0
        if not active or previous != version:
            main()
            effects()
            previous = version
        if not active:
            return
        time.sleep(30)


if __name__=='__main__':
    if sys.argv[1:] == ['--watch']:
        watch()
    else:
        main()
