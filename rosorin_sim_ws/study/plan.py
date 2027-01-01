"""Select the nine matched blocks and preserve the original arm order in each study."""
import csv
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host_paths import REPO as ROOT
RUNS = ROOT / 'local-runs'


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def orders():
    base = [r for r in read(ROOT/'results/tb-rate/summary.csv') if r['period_ms'] == '1000']
    seeds = {r['case']:r['physics_seed'] for r in base}
    assert len(seeds) == 9
    base[0],base[1] = base[1],base[0]  # z1 was started first.
    for i,r in enumerate(base,1):
        yield ('maps', 'tboz01' if i==1 else f'tbom{i:02}', r['task'], 'tb_light',
               r['case'], r['physics_seed'], 2026390100+i, 'good','light',1,'good')
    for study, prefix, entry, count, offset in [
            ('map-delay','tbag24','tb_hold',2,200),
            ('single','tbrf25','tb_hold',3,300),
            ('dual','tbrm25','tb_roam',2,400),
            ('compression','tbcp25','tb_compact',2,500),
            ('feedback','tblt25','tb_light',4,600)]:
        seen = set()
        for r in read(RUNS/prefix/'schedule.csv'):
            arm = r['arm']
            profile = r.get('profile', 'compressed' if entry=='tb_compact' else 'raw')
            condition = ('map+'+r['map_delay_s'] if study=='map-delay' else
                         arm+'-'+profile if study=='feedback' else arm)
            key = r['case'],condition
            if key in seen:
                continue  # historical engineering retests are not new arms
            seen.add(key)
            assert seeds[r['case']]==r['physics_seed']
            i = int(r['position'])
            yield (study, f'tbo{prefix[2:4]}{i:02}', r['task'], entry, r['case'],
                   r['physics_seed'],2026390000+offset+i,arm,profile,5,condition)
        assert len(seen)==9*count


if __name__=='__main__':
    data = list(orders())
    assert len(data)==len({r[1] for r in data})==len({r[6] for r in data})==126
    with (HERE/'schedule.csv').open('x') as f:
        writer=csv.writer(f)
        writer.writerow('stage task reference entry case seed session arm profile period_s condition'.split())
        writer.writerows(data)
