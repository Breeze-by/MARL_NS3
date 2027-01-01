"""Export one local simulation's central observations and goal requests for offline viewing."""
import csv
from collections import defaultdict
import json
from math import ceil
from pathlib import Path
import sys
from scene import scene_info

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO
sys.path.insert(0, str(REPO))
from tools.tb_hold.allocation import ROBOTS, RUNS, load
from tools.tb_hold.allocation_view import grid


def wifi_receipts(path):
    """Group completed business frames by receive second and robot."""
    buckets = defaultdict(lambda: [0, 0, []])
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if row['channel'] == '0':
                continue
            arrival = int(row['rx_ns'])
            down = row['src'] == '0'
            robot = int(row['dst'] if down else row['src'])
            stats = buckets[arrival // 10**9, robot]
            stats[int(down)] += int(row['bytes'])
            stats[2].append((arrival - int(row['capture_ns'])) / 1e6)
    for stats in buckets.values():
        delays = sorted(stats[2])
        stats[2] = round(delays[ceil(.95 * len(delays)) - 1], 2)
    return buckets


def export(task):
    folder = RUNS / task
    case, title, rosorin = scene_info(folder)
    scene, _, decisions = load(task, case)
    trace = folder / case / 'controller/policy-trace'
    actions = json.loads((folder / 'audit' / f'{case}.json').read_text())['actions']
    goals = json.loads((folder / f'analysis-{case}' / 'summary.json').read_text())['task_goals']
    terminals = {goal['uuid']: goal['observed_terminal'] for goal in goals}
    outcomes = {'succeeded': '到达', 'canceled': '取消', 'cancelled': '取消', 'aborted': '中止',
                'rejected': '拒绝'}
    wifi = wifi_receipts(folder / case / 'wifi/txrx.csv')
    frames = []
    for decision in decisions.values():
        row = decision[ROBOTS[0]]
        cars = []
        for index, name in enumerate(ROBOTS, 1):
            car = decision[name]
            pos = [car['pose_x'], car['pose_y']] if car['pose_x'] is not None else None
            result = ''
            if car['sent']:
                outcome = actions[car['uuid']]['observer_outcome']
                if outcome == 'terminal_outside_window':
                    terminal = terminals[car['uuid']]
                    result = '窗口结束后' + outcomes.get(terminal, terminal)
                else:
                    result = outcomes.get(outcome, outcome)
                target = [car['sent_x'], car['sent_y']]
                state = {True: '接纳新目标', False: '拒绝新目标', None: '未见回执'}[car['accepted']]
            elif car['intent'] == 'KEEP':
                target = [car['held_x'], car['held_y']] if car['held_x'] is not None else None
                state = '继续执行'
            else:
                target = None
                state = '等待' if car['intent'] == 'WAIT' else '未发出'
            cars.append(dict(pos=pos, target=target, state=state, result=result, yaw=car['yaw'],
                             wifi=wifi.get((round(row['g']) - 1, index), [0, 0, None])))
        frames.append(dict(g=row['g'], age=row['map_age_s'], cars=cars, grid=grid(trace / row['trace'])))
    data = dict(task=task, case=case, scene=scene, title=title, rosorin=rosorin, frames=frames)
    page = (HERE / 'player.html.in').read_text().replace(
        '__RUN__', json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', r'\u003c'))
    path = HERE / f'{task}.html'
    path.write_text(page)
    print(path, len(frames), 'frames')


if __name__ == '__main__':
    export(sys.argv[1])
