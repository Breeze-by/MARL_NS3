"""Prove a pause cannot release the one-shot guard or reuse a past authorization."""
import unittest
from nav.guard import Gate

MS=1_000_000
MOVE=(.15,0.,0.)


class LeaseTests(unittest.TestCase):
    def setUp(self):
        self.g=Gate()
        self.g.reconnect=True
        self.g.corrected=0
        self.sensor(0)
        self.g.update('heartbeat',0,0)
        self.assertTrue(self.g.command(0,MOVE))

    def sensor(self,k,correct=True):
        t=k*MS
        if correct:
            self.g.corrected=t
        for key in ('scan','odom','map_tf'):
            self.g.update(key,t,t)

    def time(self,k,heart=False,correct=True):
        self.sensor(k,correct)
        if heart:
            self.g.update('heartbeat',k*MS,k*MS)
        return self.g.command(k*MS,MOVE)

    def test_pause_needs_current_authorization(self):
        for k in (100,200):
            self.assertTrue(self.time(k))
        self.assertFalse(self.time(230))
        self.assertIsNone(self.g.fault)
        self.assertFalse(self.g.resume(230*MS,230*MS))
        self.assertFalse(self.time(310,True))
        self.assertFalse(self.g.resume(310*MS,229*MS))
        self.assertTrue(self.g.resume(310*MS,230*MS))
        self.assertFalse(self.g.resume(310*MS,230*MS))
        self.assertTrue(self.g.command(310*MS,MOVE))

    def test_original_hard_timeout_survives_new_data(self):
        for k in range(50,501,50):
            self.time(k)
        self.assertEqual(self.g.when,500*MS)
        self.assertEqual(self.g.fault,'heartbeat')
        self.assertFalse(self.time(550,True))
        self.assertFalse(self.g.resume(550*MS,self.g.hold))

    def test_corrected_scan_must_return(self):
        for k in (100,200,300):
            self.assertTrue(self.time(k,True,False))
        self.assertFalse(self.time(350,True,False))
        self.assertFalse(self.g.resume(350*MS,350*MS))
        self.assertFalse(self.time(400,True))
        self.assertTrue(self.g.resume(400*MS,350*MS))
        self.assertTrue(self.g.command(400*MS,MOVE))


class ObservationMoveTests(unittest.TestCase):
    def test_stationary_reposition_expires_without_touching_another_goal(self):
        from nav.fleet import Dispatch, NS
        from types import SimpleNamespace
        car=1
        hq=Dispatch('passage',{1:(0.,0.),2:(1.,2.),3:(3.,0.)},[])
        hq.mode='explore'
        hq.traffic=SimpleNamespace(update=lambda t,s:{},canceling={})
        hq.states={i:dict(ready=True,fault=None,seq=i,status='active',waiting=False,
                          x=0.,y=0.) for i in (1,2,3)}
        hq.grids={i:{} for i in hq.states}
        hq.seq=14
        hq.states[car]['seq']=14
        hq.pending={car:14,2:2}
        hq.recovery=(car,14,True)
        hq.reposition_watch=(10*NS,(0.,0.),(-.30,-.26))
        sent=[]
        for t in (21*NS,22*NS):
            for s in hq.states.values():
                s['stamp']=t
            hq.decide(t,lambda *v:sent.append(v))
        self.assertEqual(sent,[(1,False,dict(type='traffic',seq=14,command='cancel'))])
        self.assertEqual(hq.pending,{1:14,2:2})  # still await a real acknowledgement
        self.assertEqual(hq.log[-1][2],'return_no_progress')
