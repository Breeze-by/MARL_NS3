"""Read-only EXP-08 schedule, safety gate and delayed submission tests."""
from collections import Counter, defaultdict
from contextlib import redirect_stdout
from copy import deepcopy
from io import StringIO
from itertools import pairwise
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import unittest

from . import audit, batch, plan


class ScheduleTests(unittest.TestCase):
    @unittest.skipUnless((batch.RUNS/'tb8fix18/audit/d1b.json').exists(),'needs closed original fixed pilots')
    def test_s02_decision_never_waives_other_failures_or_safety(self):
        batch.fixed_gate()
        original=batch.read
        for name,change in [('n1b',{'unauthorized_occupancy':[{'robot':'tb3','g':88.}]}),
                            ('n1a',{'positive_contact':True}),
                            ('n1n',{'gate_pass':True}),
                            ('i1b',{'gate_pass':False}),
                            ('d1a',{'native_qualified':False})]:
            def changed(path):
                row=original(path)
                if path.parent.name=='audit' and path.stem==name:
                    row.update(change)
                return row
            with (self.subTest(case=name),patch.object(batch,'read',changed),
                  self.assertRaisesRegex(RuntimeError,name)):
                batch.fixed_gate()
        with patch.object(batch,'read',lambda p: dict(original(p),id='old') if p==batch.DECISION else original(p)):
            with self.assertRaisesRegex(ValueError,'S02'):
                batch.fixed_gate()

    def test_seal_dry_pilot_and_identical_startup_successor(self):
        """Use the real preparer with a prebuilt native observer. No entry is released."""
        with TemporaryDirectory(dir=batch.RUNS,prefix='tb8-') as tmp:
            task=Path(tmp)/'tb8dry'
            spec=plan.manifest(task.name,'pilot',2026131101)
            def prebuilt(cmd,log):
                self.assertIn('--build-only',cmd)
                copy2(batch.RUNS/'tb98pilot/observe/.exp02-native-contacts',task/'observe')
            with (patch.object(batch.t98.layouts,'original_invoke',prebuilt),
                  patch.object(batch.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                batch.prepare_task(task,spec)
                replacement = dict(spec['slots'][1],identity='d1f1a1c1r',session=2026131202)
                batch.run.save(task/'d1f1a1c1r.retry.json',replacement)
                batch.prepare_task(task,spec,successor=replacement)
            self.assertFalse((task/'execution.jsonl').exists())
            self.assertFalse(list((task/'ready').iterdir()))
            for slot in [*spec['slots'],replacement]:
                case=(task/slot['identity']).relative_to(batch.REPO)
                ready=batch.read(task/'prepared'/f'{case.name}.json')['ready']
                self.assertFalse(ready['execution_authorized'])
                self.assertEqual(ready['network']['session_id'],slot['session'])
                self.assertIn(batch.run.relative(batch.DECISION),ready['exp02']['source_bindings'])
                self.assertEqual(ready['exp08'],audit.validate_order(case,ready))
            # Stop at the call to the T98 host. No simulation or ROS process is released.
            with patch.object(batch.t98,'execute') as host:
                batch.execute(task,spec,spec['slots'][0])
                host.assert_called_once_with(task,spec['slots'][0])

    def test_formal_seeds_and_order(self):
        spec = plan.manifest('tb8main18','formal',2026133101,witnesses=['tb8pil18'])
        slots = spec['slots']
        self.assertEqual(len(slots),72)
        self.assertEqual(len(set(s['identity'] for s in slots)),72)
        self.assertEqual({s['network_seed'] for s in slots},{2026124100})
        self.assertEqual({s['session'] for s in slots},set(range(2026133101,2026133173)))
        groups = defaultdict(list)
        for s in slots:
            groups[s['block']].append(s)
            self.assertEqual(plan.condition(s['identity']+'r'),plan.condition(s['identity']))
        self.assertEqual(len(groups),12)
        self.assertEqual(len({s['physics_seed'] for s in slots}),12)
        positions, transitions = Counter(), Counter()
        for block,group in groups.items():
            self.assertEqual(len({s['physics_seed'] for s in group}),1)
            order = [s['arm'] for s in group]
            self.assertEqual(sorted(order),list('ABCDEF'))
            positions.update(enumerate(order))
            transitions.update(pairwise(order))
        self.assertEqual((len(positions),set(positions.values())),(36,{2}))
        self.assertEqual((len(transitions),set(transitions.values())),(30,{2}))
        changed = deepcopy(spec)
        changed['slots'][3]['session'] += 1
        with self.assertRaises(ValueError):
            plan.check_manifest(Path('tb8main18'),changed)

    def test_pilot_and_pressure_are_separate(self):
        main = plan.manifest('tb8pil18','pilot',2026131101)
        self.assertEqual(''.join(s['arm'] for s in main['slots']),'ABFCEDDECFBA')
        self.assertEqual({s['physics_seed'] for s in main['slots']},{88698309,213428873})
        pressure = plan.manifest('tb8stress','pressure',2026132001,pressure=[('r4','BC',55)])
        self.assertEqual([s['identity'] for s in pressure['slots']],['r4f1a1c1','r4f1a1c2'])
        x = plan.manifest('tb8x','pressure',2026132401,pressure=[('x1','ABC',711)])
        self.assertEqual({s['physics_seed'] for s in x['slots']},{711})
        self.assertEqual({s['reference'] for s in x['slots']},{'x'})
        with self.assertRaises(ValueError):
            plan.manifest('tb8pil18','pressure',2026131101,pressure=[('d2','BC',55)])
        with self.assertRaises(ValueError):
            plan.manifest('tb8main18','formal',2026133101)
        self.assertNotEqual(plan.selected_entries(main['slots'][0]),plan.selected_entries(main['slots'][1]))

    def test_unqualified_prefix_and_monitor_gap_cannot_dispatch(self):
        task = Path('tb8pil18')
        spec = plan.manifest(task.name,'pilot',2026131101)
        args = SimpleNamespace(action='run',limit=12)
        with patch.object(batch,'execute') as launch:
            for state,gap in [('UNQUALIFIED_PRESERVED',False),('AUDITED',True)]:
                row = dict(spec['slots'][0],state=state,review_gap=gap)
                with patch.object(batch,'progress',return_value=[row]), self.assertRaises(ValueError):
                    batch.dispatch(task,spec,args)
            launch.assert_not_called()


class DelayedSubmissionTests(unittest.TestCase):
    def setUp(self):
        self.events = defaultdict(list)
        self.events['goal_reserved'] = [dict(robot='tb2',token=3,sim=35.,decision_id=3)]
        self.events['exp08_wait'] = [dict(robot='tb2',token=3,sim=35.,decision_id=3,target=[1.,2.],uuid=None)]
        self.events['exp08_wait_end'] = [dict(robot='tb2',token=3,sim=52.,outcome='granted')]
        self.actions = {'v':dict(robot='tb2',token=3,request_g=52.,decision_id=6,goal=[1.,2.])}

    def test_preserve_reservation_and_real_submit_ids(self):
        audit.bind_submissions(self.events,self.actions)
        self.assertEqual(self.actions['v']['selection_decision_id'],3)
        self.assertEqual(self.actions['v']['submit_decision_id'],6)
        self.assertTrue(self.actions['v']['queued'])

    def test_must_grant_before_submit_with_same_target(self):
        for bad in [dict(request_g=51.),dict(goal=[1.,2.1])]:
            with self.assertRaises(ValueError):
                audit.bind_submissions(self.events,{'v':dict(self.actions['v'],**bad)})
        with self.assertRaises(ValueError):
            audit.bind_submissions(self.events,{})

    def test_pending_withdrawal_needs_real_unsubmitted_terminal(self):
        self.events['exp08_wait_end'][0]['outcome']='withdrawn'
        with self.assertRaises(ValueError):
            audit.bind_submissions(self.events,{})
        self.events['goal_terminal'].append(dict(robot='tb2',token=3,uuid=None,status='queued_unsubmitted'))
        audit.bind_submissions(self.events,{})
        with self.assertRaises(ValueError):
            audit.bind_submissions(self.events,self.actions)


if __name__ == '__main__':
    unittest.main()
