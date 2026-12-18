"""Fixed EXP-08 invariants and two archived physical witnesses. No simulation."""
from copy import deepcopy
import json
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools.exp03 import test_cbs
from tools.exp08 import execution, fixed, fixed_audit, fixed_hq, fixed_orders


class FixedOrders(unittest.TestCase):
    def test_scheduled_exposures_and_solver_proofs(self):
        plan = fixed.schedule(Path('tb8fix18'),fixed.SESSION_BASE)
        self.assertEqual([r['identity'] for r in plan['slots']],
                         ['i1n','i1a','i1b','n1b','n1a','n1n','d1a','d1b'])
        self.assertEqual([r['physics_seed'] for r in plan['slots']],
                         [347520908]*3+[131258520]*3+[1029856643]*2)
        for scenario in fixed.FIXTURES:
            if scenario != 'S07':
                control = fixed.build(scenario,'NR')
                self.assertNotIn('resource_leasing',control)
            arms = [fixed.build(scenario,variant) for variant in ('C1','C2')]
            self.assertEqual(arms[0]['goals'],arms[1]['goals'])
            for order in arms:
                if scenario != 'S07':
                    self.assertEqual(order['goals'],control['goals'])
                with patch.dict(fixed_audit.passage.SIDES,S07=fixed_audit.passage.SIDES['S01']):
                    audited = fixed_audit.passage.plan_audit(order,scenario)
                plan = order['exp03_discrete_plan']
                cost = test_cbs.brute_force_cost(plan['graph'],plan['tasks'],plan['limits']['horizon'])
                self.assertEqual(audited['recomputed_cost'],cost)
                if scenario=='S07':
                    self.assertEqual(plan['resource_visits'][0]['robot'],'tb1')
                    self.assertEqual(plan['paths']['5'].index('intersection'),3)
                    self.assertEqual(order['motion_holds']['holds'][0]['start_g'],59.5)
            self.assertEqual(arms[0]['exp03_discrete_plan']['paths'] !=
                             arms[1]['exp03_discrete_plan']['paths'],scenario=='S01')

    def test_prepare_all_three_scenarios_without_admission(self):
        with TemporaryDirectory(dir=fixed.ROOT/'local-runs',prefix='tb8dry-') as tmp:
            task = Path(tmp)
            manifest = fixed.schedule(task,2026121000)
            fixed.plan(task,manifest)
            copy2(fixed.base.SOURCE/'observe/.exp02-native-contacts',task/'observe')
            for slot in manifest['slots']:
                fixed.prepare(task,slot)
                name = slot['identity']
                ready = fixed.read(task/'prepared'/f'{name}.json')['ready']
                self.assertFalse(ready['execution_authorized'])
                self.assertEqual(ready['exp08_fixed']['slot'],slot)
                self.assertEqual(ready['coordination_variant']['hq_bootstrap'],
                                 fixed.ENTRIES[slot['variant']])
                self.assertIn('tools/exp08/execution.py',ready['exp02']['source_bindings'])
                self.assertEqual('motion_hold_profile' in ready['exp02'],slot['scenario']=='S07')
                self.assertEqual(ready['fixed_seeds']['physics_seed'],slot['physics_seed'])
                self.assertEqual(ready['fixed_seeds']['network_seed'],slot['network_seed'])


class CommonLease(unittest.TestCase):
    def test_unlicensed_single_occupancy_including_handback_boundary(self):
        tracks = {'tb1':([50,55,60,65],[1.,-.1,-.1,0.]),'tb2':([54,55,56],[0.,-.1,.1])}
        grants = [dict(owner='tb1',grant={'sim':55},release={'sim':65})]
        self.assertEqual(fixed_audit.unauthorized_frames(tracks,grants),
                         [dict(robot='tb1',g=65),dict(robot='tb2',g=54),dict(robot='tb2',g=55)])

    def test_sole_ownership_and_terminal_ack(self):
        for holder,occupants,extend,expected in ((None,[],False,True),('tb1',[],False,False),
                (None,['tb2'],False,False),('tb2',[],True,False),('tb1',['tb1'],True,True)):
            self.assertEqual(execution.may_grant(owner='tb1',occupants=occupants,
                              held_by=holder,continuation=extend),expected)
        fields = dict(accepted='a',uuid='a',raw_status=4,terminal='succeeded',
                      result_ack='a',handle_free=True,idle=True)
        self.assertTrue(execution.action_closed(**fields))
        for field,value in (('accepted','b'),('result_ack','x'),('uuid',None),('idle',False),
                            ('raw_status',5),('terminal','aborted'),('handle_free',False)):
            self.assertFalse(execution.action_closed(**dict(fields,**{field:value})))
        gate = dict(owner='tb1',occupants=['tb1'],attempted=False,closed=True,idle=True,
                    handle_free=True,stationary=True,fresh=True)
        self.assertTrue(execution.may_clear_once(**gate))
        for key in ('fresh','idle','closed','handle_free','attempted','stationary'):
            self.assertFalse(execution.may_clear_once(**dict(gate,**{key:not gate[key]})))
        for occ in ([],['tb2'],['tb1','tb2']):
            self.assertFalse(execution.may_clear_once(**dict(gate,occupants=occ)))

    def test_archived_clearance_and_held_success(self):
        root = fixed.ROOT/'local-runs/tbpass15'
        held = fixed.read(root/'audit/n1a.json')['visits'][1]
        proof = fixed.read(root/'audit/n1b.json')['lease_audit']['leases'][1]
        self.assertEqual(held['end_goal_outcome'],'succeeded')
        self.assertIsNone(held['confirmed_clear_g'])
        with (root/'n1a/peer-keepout.jsonl').open() as stream:
            sample = next(json.loads(row) for row in stream if json.loads(row)['generated_sim']>=85)
        bounds = [-1.,-.45,1.74,.45]
        target = (2.32,.08)
        self.assertFalse(fixed_hq.past_exit(bounds,target,sample['poses']['tb1']))
        self.assertFalse(fixed_hq.past_exit(bounds,target,(2.04,0.)))
        self.assertFalse(fixed_hq.past_exit(bounds,target,(-2.,0.)))
        release = proof['release']
        receipt = release['clear_samples']
        times = dict(entered_g=release['entry']['odom_g'],terminal_g=release['terminal_g'])
        for field in ('entered_g','terminal_g'):
            self.assertFalse(execution.advance_clear([],receipt[0],**dict(times,**{field:None})))
        clear = []
        for i,s in enumerate(receipt):
            self.assertEqual(execution.advance_clear(clear,s,**times,
                direction_ok=fixed_hq.past_exit(bounds,target,s['xy'])),i==2)
        self.assertEqual(clear,receipt)
        for invalid in (None,dict(receipt[1],occupied_by=['tb2']),dict(receipt[1],footprint_gap_m=0.)):
            clear = [receipt[0]]
            self.assertFalse(execution.advance_clear(clear,invalid,**times))
            self.assertFalse(clear)
        for changed in (dict(peer_sequence=receipt[0]['peer_sequence']),dict(odom_g=receipt[0]['odom_g'])):
            clear = [receipt[0]]
            self.assertFalse(execution.advance_clear(clear,dict(receipt[1],**changed),**times))
            self.assertEqual(len(clear),1)
        self.assertFalse(execution.advance_clear([receipt[0]],receipt[2],**times))

    def test_original_goals_and_supplementary_zone(self):
        order = fixed.build('S02','C2')
        extended = fixed_orders.with_clearance(order)
        self.assertEqual(len(order['goals']),9)
        self.assertEqual(extended['goals'][:9],order['goals'])
        parent,child = order['goals'][5],extended['goals'][-1]
        region = fixed_hq.base.region
        a,b,c,d = child['endpoint_zone']
        self.assertFalse(region.contains(child['endpoint_zone'],(parent['x'],parent['y'])))
        self.assertGreater(a-1.74-fixed_hq.base.RADIUS_M,.25)
        for xy in ((a,b),(c,d)):
            self.assertTrue(region.contains(parent['endpoint_zone'],xy))
        bad = deepcopy(extended)
        bad['goals'][-1]['endpoint_zone'][0] = 1.85
        with self.assertRaises(ValueError):
            fixed_hq.recovery.load_profile(bad)


if __name__ == '__main__':
    unittest.main()
