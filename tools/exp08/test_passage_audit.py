"""Directional crossing, handoff and solver checks on synthetic post-exit evidence."""
from collections import defaultdict
import json
import unittest

from . import geometry, passage_audit as audit, solver


BOX = [-.30,-.30,.30,.30]
CORNERS = [[-.15,-.15],[.15,-.15],[.15,.15],[-.15,.15]]


def participants():
    rows = dict(tb1=dict(route=[[-1,0],[0,0],[1,0]],entry_side='xmin',exit_side='xmax',committed=False),
                tb2=dict(route=[[0,-1],[0,0],[0,1]],entry_side='ymin',exit_side='ymax',committed=False))
    return rows


def sample(num,x,occupied):
    g = round(25+num*.1,2)
    return dict(peer_sequence=num,generated_g=g,odom_g=g,xy=[x,0],occupied_by=['tb1'] if occupied else [],
                footprint_gap_m=geometry.gap(BOX,(x,0)))


def history():
    positions = [-1,-.8,-.55,-.4,-.1,.2,.4,.55,.8,1,1,1,1,1]
    model = {r:{round(25+i*.1,2):((x,0.,0.) if r=='tb1' else (2.,2.,0.))
                for i,x in enumerate(positions)} for r in ('tb1','tb2','tb3')}
    series = audit.evidence.footprint_series([dict(id='p',bounds=BOX)],model,CORNERS)['p']
    common = dict(robot='tb1',lease_id='p/1',token=1,uuid='a',resource='p',bounds=BOX)
    events = defaultdict(list)
    grant = dict(common,sim=25.,journal_index=0,predecessor_lease_id=None,committed=False,
                 entry_side='xmin',exit_side='xmax',occupied_at_grant=False)
    events['grant'].append(grant)
    events['bind'].append(dict(common,sim=25.1,journal_index=1))
    enter = sample(2,-.55,True)
    events['entry'].append(dict(common,sim=25.21,journal_index=2,sample=enter))
    clear = [sample(i,1.,False) for i in (10,11,12)]
    for i,s in enumerate(clear,1):
        events['clear'].append(dict(common,sim=s['odom_g']+.01,journal_index=2+i,sample=s,clear_count=i))
    events['release'].append(dict(common,sim=26.23,journal_index=6,clear_samples=clear,entry=enter,
                                  terminal_g=25.91,direction_ok=True,raw_status=4))
    goal=dict(robot='tb1',token=1,request_g=25.,response_g=25.10,raw_terminal_g=25.9,
              a0_terminal_ack_g=25.91,verified=True,raw_status=4)
    relay = dict(motions=[dict(robot='tb1',lease_id='p/1',uuid='a',g=25.12)],consumed={'tb1':[25.15]})
    return grant,events,model,series,CORNERS,{'a':goal},relay,26.30


class PassageTests(unittest.TestCase):
    def test_accepted_route_is_bound_to_original_owner_and_real_plan(self):
        p = participants()
        p['tb1'].update(source='actual_nav2_plan',committed=True,token=8,uuid='active',target=[1,0],plan_g=39.)
        p['tb2'].update(source='F1_local_predecessors')
        obs=dict(map_version=19,robots=[dict(id='tb1',state='active',target=[1,0],task_token=8,
                                               action_uuid='active'),dict(id='tb2',state='idle')])
        rows=dict(traditional_real_decision=[dict(decision_id=4,observed_state_and_candidates=obs)],
                  exp08_intent=[dict(robot='tb2',decision_id=4,map_version=19,route=p['tb2']['route'])],
                  exp08_solve=[dict(decision_id=4,map_version=19,participants=p)],
                  plan_receipts=[dict(robot='tb1',owner_token=8,associated_request_uuid='active',plan_g=39.)])
        audit.check_inputs(rows)
        rows['plan_receipts'][0]['associated_request_uuid']='stale'
        with self.assertRaises(ValueError):
            audit.check_inputs(rows)

    def test_solver_identity_and_order_are_reconstructed(self):
        for variant in ('C1','C2'):
            p = participants()
            result=solver.solve(variant,p)
            queued=result['order'][1:]
            parking={r:dict(known=True,stationary=True,minimum_separation_m=1.) for r in queued}
            e = json.loads(json.dumps(dict(participants=p,bounds=BOX,resource='p',solution=result,
                                            parking=parking,rejection=None,decision_id=1,map_version=1,
                                            changed_robots=queued,sim=25.)))
            self.assertEqual(len(audit.verify_solution(e,variant)['order']),2)
            e['solution']['order'].reverse()
            with self.assertRaises(ValueError):
                audit.verify_solution(e,variant)

    def test_both_online_and_physical_exit_required(self):
        args = history()
        visit = audit.visit(*args)
        self.assertTrue(visit['strict'])
        self.assertTrue(visit['crossed'])
        self.assertEqual(visit['violations'],[])
        args[0]['exit_side']='ymax'
        self.assertFalse(audit.visit(*args)['strict'])
        early = history()
        after = early[:-1] + (25.8,)
        self.assertTrue(audit.visit(*after)['retained_at_end'])
        self.assertFalse(audit.visit(*after)['strict'])

    def test_reject_stale_evidence_or_missing_uuid_closure(self):
        args = history()
        args[1]['clear'][2]['sim']+=.5
        self.assertIn('invalid_online_handback',audit.visit(*args)['violations'])
        args = history()
        args[5]['a']['verified']=False
        self.assertIn('invalid_terminal_or_ack',audit.visit(*args)['violations'])
        args = history()
        args[1]['release'][0]['uuid']='b'
        self.assertFalse(audit.visit(*args)['strict'])

    def test_cooccupancy_and_lease_before_physical_exit(self):
        args = history()
        args[3]['tb2'][1][4]=-.1
        row = audit.visit(*args)
        self.assertIn('nonowner_entry',row['violations'])
        self.assertEqual(row['occupancy']['cooccupied_samples'],1)
        self.assertFalse(row['strict'])

    def test_handoff_requires_changed_dispatch_and_two_passages(self):
        args = history()
        left = audit.visit(*args)
        right = dict(left,robot='tb2',lease_id='p/2',grant_g=26.25,predecessor_lease_id='p/1',
                     first_occupied_g=27.,grant_index=7)
        w = dict(resource='p',robot='tb2',holder='tb1',outcome='granted',start_g=25.,wait_s=1.25)
        s = dict(resource='p',changed_robots=['tb2'])
        def pair():
            return audit.handoffs([left,right],[w],[s],{'p':args[3]},30.)[0]
        self.assertTrue(pair()['strict'])
        s['changed_robots']=[]
        self.assertFalse(pair()['strict'])
        right['grant_g']=26.
        with self.assertRaises(ValueError):
            pair()


if __name__=='__main__':
    unittest.main()
