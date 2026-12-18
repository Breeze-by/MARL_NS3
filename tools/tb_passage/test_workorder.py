"""Pure graph and fixed-task checks. No simulator, actuator or historical replay."""
import json
from itertools import permutations
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory
import unittest

from tools.exp02.region_goal_bootstrap import load_regions
from tools.exp03.cbs import _first_conflict
from tools.exp03.test_cbs import brute_force_cost
from .batch import ENTRIES, ROOT, plan, prepare, read, schedule
from .workorder import FIXTURES, SOURCE, bay_visits, build


class PassageOrder(unittest.TestCase):
    def test_matched_releases_and_discrete_solutions(self):
        for scenario, fixture in FIXTURES.items():
            original = json.loads((SOURCE/'workorders'/f'{fixture}.json').read_text())
            nr = build(scenario,'NR')
            self.assertEqual(nr['goals'], original['goals'])
            self.assertNotIn('resource_leasing',nr)
            self.assertNotIn('exp03_discrete_plan',nr)
            c1, c2 = (build(scenario,arm) for arm in ('C1','C2'))
            for order in (c1,c2):
                self.assertEqual({key:order[key] for key in nr},nr)
                self.assertEqual(load_regions(order),load_regions(nr))
                plan = order['exp03_discrete_plan']
                paths = tuple(plan['paths'].values())
                self.assertIsNone(_first_conflict(paths))
                optimal = brute_force_cost(plan['graph'],plan['tasks'],plan['limits']['horizon'])
                self.assertEqual(sum(len(p)-1 for p in paths),optimal)
            for key in ('graph','tasks'):
                self.assertEqual(c1['exp03_discrete_plan'][key],c2['exp03_discrete_plan'][key])

    def test_repeated_counterflow_visits_and_rejected_shortcut(self):
        for variant in ('C1','C2'):
            order = build('S02',variant)
            plan = order['exp03_discrete_plan']
            visits = plan['resource_visits']
            self.assertEqual([(v['step'],v['robot']) for v in visits], [(1,'tb2'),(2,'tb1'),(3,'tb2')])
            self.assertEqual([v['goal_ids'] for v in visits], [['2','4'],['5','6'],['7','8','9']])
            self.assertEqual(order['resource_leasing']['resources']['counterflow']['goal_chains'],
                             [v['goal_ids'] for v in visits])
            with self.assertRaises(ValueError):
                bay_visits(order, dict(plan['paths'],tb2=['east','counterflow','west']))

    def test_balanced_blocks(self):
        slots = schedule()['slots']
        blocks = [slots[i:i+3] for i in range(0,len(slots),3)]
        self.assertEqual(len({r['session'] for r in slots}),18)
        self.assertEqual(len({r['physics_seed'] for r in slots}),6)
        self.assertCountEqual([tuple(r['variant'] for r in b) for b in blocks],list(permutations(('NR','C1','C2'))))
        for block in blocks:
            self.assertEqual(len({(r['scenario'],r['network_seed'],r['physics_seed']) for r in block}),1)
        for scenario in FIXTURES:
            self.assertCountEqual([b[0]['variant'] for b in blocks if b[0]['scenario']==scenario],['NR','C1','C2'])

    def test_static_preparation_does_not_release(self):
        # Only exercise the preparers. A live batch builds its own observer.
        with TemporaryDirectory(dir=ROOT/'local-runs',prefix='tbp-') as tmp:
            work = Path(tmp)
            manifest = schedule(work,2026128900)
            plan(work,manifest)
            copy2(SOURCE/'observe/.exp02-native-contacts',work/'observe')
            for slot in manifest['slots'][:6]:
                name = slot['identity']
                prepare(work,slot)
                ready = read(work/'prepared'/f'{name}.json')['ready']
                self.assertFalse(ready['execution_authorized'])
                self.assertEqual(ready['tb_passage'],slot)
                self.assertEqual(ready['coordination_variant']['hq_bootstrap'],ENTRIES[slot['variant']])
                self.assertEqual(ready['fixed_seeds']['physics_seed'],slot['physics_seed'])
                self.assertEqual(ready['network']['native_rng_seed'],slot['network_seed'])
