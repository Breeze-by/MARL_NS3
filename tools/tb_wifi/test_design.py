from collections import Counter
from itertools import groupby, permutations
import unittest

from .design import ARMS, historical, restricted, schedule
from tools.tb_t98 import baseline


class DesignTest(unittest.TestCase):
    def test_balanced(self):
        slots = list(schedule())
        self.assertEqual(slots,list(schedule()))
        for field in ('task','session'):
            self.assertEqual(len(set(r[field] for r in slots)),len(slots))
        seeds = {}
        for row in slots:
            self.assertEqual(seeds.setdefault(row['block'],row['physics_seed']),row['physics_seed'])
            baseline.schedule(row['task'],[(row['case'],row['physics_seed'],row['session'])])
        for layout in 'wxob':
            main = [r for r in slots if r['block'][0]==layout and r['cohort']=='primary']
            blocks = [[r['arm'] for r in g] for _,g in groupby(main,key=lambda r:r['block'])]
            for arms in (*blocks,*zip(*blocks)):
                self.assertCountEqual(arms,ARMS)
            self.assertEqual(Counter(pair for b in blocks for pair in zip(b,b[1:])),
                             Counter(permutations(ARMS,2)))
            repeats = [r for r in slots if r['block'][0]==layout and r['cohort']=='repeat']
            self.assertCountEqual([r['arm'] for r in repeats],['d0','good'])
            self.assertEqual(repeats[0]['block'],repeats[1]['block'])

    def test_censoring(self):
        miss = dict(outcome='not_reached_within_budget',window_s='120',T98_s='')
        self.assertEqual(restricted(miss),120)
        self.assertFalse(miss['T98_s'])
        with self.assertRaises(ValueError):
            restricted(dict(miss,window_s='119'))
        rows = [r for r in historical() if r['arm']=='good']
        self.assertEqual([(r['qualified_pairs'],r['arm_censored'],r['arm_engineering_error'])
                          for r in rows],[(18,1,2),(19,1,1)])
