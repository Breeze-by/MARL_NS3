"""Paired T98 statistics with censoring, monitor gaps and untriggered windows."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from . import analysis, plan, report


def block(name, times):
    return [dict(block=name,map=name[0],physics_seed=1,identity=name+arm,arm=arm,
                 assignment=analysis.LABEL[arm][2:4],strict=True,eligible=True,T95_s=0.,T98_s=t)
            for arm,t in zip(analysis.ARMS,times,strict=True)]


class Comparisons(unittest.TestCase):
    def test_unrun_positions_are_retained_in_a_new_output_directory(self):
        with TemporaryDirectory() as tmp:
            output=Path(tmp)/'snapshot'
            task=Path(tmp)/'tb8pil18'
            task.mkdir()
            analysis.previous.run.save(task/'plan.json',plan.manifest(task.name,'pilot',2026131101))
            data=analysis.collect(task)
            self.assertEqual(len(data[2]),12)
            self.assertFalse(data[1])
            self.assertTrue(all(r['status']=='UNRUN' and not r['eligible'] for r in data[2]))
            report.publish(task,output,draw=False)
            self.assertEqual(len((output/'slots.csv').read_text().splitlines()),13)
            self.assertIn('0 个位置可评价',(output/'README.md').read_text())

    def test_unreached_and_missing_differ(self):
        rows = block('r1',[None]*6) + block('d1',[1.,2.,3.,4.,5.,6.])
        rows += block('h1',[4.,4.,4.,None,8.,9.]) + block('o1',[4.,4.,4.,5.,5.,5.])
        rows[-1].update(eligible=False,strict=False)
        rows[6+3]['strict']=False
        pairs = analysis.pair_records(rows)
        effect = {e['sample']:e for e in analysis.effects(pairs)
                  if e['scope']=='all' and e['level']=='T98' and e['contrast']=='F1A2C1-F1A2C0'}
        self.assertEqual(effect['common3']['n'],3)
        self.assertEqual(effect['strict3']['n'],2)
        self.assertEqual(effect['paired']['n'],4)
        self.assertEqual(effect['common3']['first_only'],1)
        self.assertEqual(effect['common3']['neither'],1)
        self.assertEqual(effect['common3']['paired_times'],1)
        self.assertEqual(effect['common3']['mean_delta_s'],1.)
        self.assertIsNone(effect['strict3']['median_delta_s'])

    def test_difference_in_differences_requires_complete_six_arms(self):
        rows = block('r1',[10,12,10,12,11,12]) + block('o1',[10,11,12,None,9,None])
        rows += block('d1',[10,10,10,10,10,10])
        rows[-1].update(eligible=False,strict=False)
        paired, aggregated=analysis.interactions(rows)
        r = [x for x in paired if x['level']=='T98' and x['contrast']=='C1-C0']
        self.assertEqual([x['delta_success'] for x in r],[0,1])
        self.assertEqual([x['delta_s'] for x in r],[-3,None])
        all_effects = [x for x in aggregated if x['level']=='T98' and x['contrast']=='C1-C0'
                       and x['scope']=='all' and x['sample']=='common6']
        self.assertEqual(all_effects[0]['delta_rate'],.5)
        self.assertEqual(all_effects[0]['paired_times'],1)


if __name__=='__main__':
    unittest.main()
