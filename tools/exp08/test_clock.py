"""Exercise exact-nanosecond wire encoding against the unchanged ROS relay.

Run via bash net01/ros-python.sh -m unittest tools.exp08.test_clock.
No ROS nodes, launch processes or simulation artifacts are created.
"""
import ast
import inspect
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import RLock
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from . import coordinator as original, relay
from .explore_config import VERSION
from tools.exp03.resource_leasing import ROBOTS

NS = 1_000_000_000
AT = 42 * NS
CODE = Path(__file__).resolve().parent
UUID = 'a' * 32


def derived():
    # Build the exact same overlay as the task runner, in memory.
    with (CODE/'coordinator_clock.patch').open('rb') as changes:
        src = subprocess.check_output(['patch','--silent','--batch','--fuzz=0','-o','-',
                                       CODE/'coordinator.py'],stdin=changes)
    module = ModuleType('tools.exp08.derived_clock')
    module.__package__ = 'tools.exp08'
    with patch.dict(sys.modules, {module.__name__:module}):
        exec(compile(src,'clock-coordinator.py','exec'),module.__dict__)
    return module


def reader():
    # Relay is a local class created only under rclpy.init(). Exercise
    # its actual closed-open interval check without starting middleware.
    tree = ast.parse(inspect.getsource(relay.base.main))
    method, = [m for m in ast.walk(tree) if isinstance(m,ast.FunctionDef)
               and m.name=='current_permit']
    local = {}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<current_permit>','exec'),
         vars(relay.base),local)
    return local['current_permit']


class Clock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.v2 = derived()
        cls.current = staticmethod(reader())

    def setUp(self):
        self.ns = 34_980_000_000
        self.robots = {r:SimpleNamespace(token=1,state='idle',pose=None) for r in ROBOTS}
        self.robots['tb1'] = SimpleNamespace(token=1,state='active',target=(2.,0.),uuid=UUID,
                                            cancel_requested=False)
        self.node = SimpleNamespace(now=lambda:self.ns*1e-9,lock=RLock(),
                 request_uuids={('tb1',1):UUID},record=Mock(),
                 allocator=SimpleNamespace(robots=self.robots,halted=False,apply=Mock(),
                                           emit=Mock(),active_route_guard=Mock(),get_observation=Mock()))
        self.startup = SimpleNamespace(failure=None, contract={
            'first_decision_ns':25*NS,'decision_permission_end_ns':140*NS})
        self.wires = []
        self.state = relay.DriveState()
        self.client = SimpleNamespace(states={'tb1':self.state},now_g=None)

    def sender(self, module):
        c = module.Coordinator(self.node,self.startup,17,'C1',self.wires.append,None)
        c.tasks['tb1',1] = module.Task('tb1',1,(2.,0.),1,1,25.,
                            request_g=self.node.now(),accepted_g=self.node.now(),uuid=UUID)
        return c

    def issue(self, c, *, convert=True, at=AT):
        self.wires.clear()
        c.heartbeat()
        row=self.wires[0]
        if convert:
            row=json.loads(json.dumps(row))
        self.state.received_permit(row,'tb1',at,nav_lease=True)
        self.client.now_g = self.ns/NS
        return row

    def test_same_ros_instant_old_and_aligned(self):
        old = self.sender(original)
        old_row = self.issue(old)
        self.assertIsNone(self.current(self.client,'tb1',AT))
        self.assertGreater(old_row['issued_g'],self.client.now_g)
        corrected = self.sender(self.v2)
        corrected.seq = old.seq
        row = self.issue(corrected)
        self.assertEqual(row['issued_g'],34.98)
        self.assertEqual(row['action']['request_g'],34.98)
        self.assertEqual(corrected.tasks['tb1',1].request_g,old_row['action']['request_g'])
        self.assertEqual(self.current(self.client,'tb1',AT).active_uuid,UUID)
        self.assertEqual(corrected.clock_changes,1)

    def test_all_10ms_ticks_and_exact_edges(self):
        c=self.sender(self.v2)
        for self.ns in range(25*NS,140*NS,10_000_000):
            c.tasks['tb1',1].request_g=self.node.now()
            row=self.issue(c,convert=False)
            self.assertEqual(row['action']['request_g'],self.ns/NS)
            for delta,ok in ((-1,False),(0,True),(1,True),(249_999_999,True),(250_000_000,False)):
                self.client.now_g=(self.ns+delta)/NS
                self.assertEqual(self.current(self.client,'tb1',AT) is not None,ok,self.ns)
        self.assertEqual(c.clock_changes,4733)

    def test_wall_age_and_revocation_still_win(self):
        c=self.sender(self.v2)
        self.issue(c)
        self.assertIsNone(self.current(self.client,'tb1',AT-1))
        self.assertIsNotNone(self.current(self.client,'tb1',AT+350_000_000))
        self.assertIsNone(self.current(self.client,'tb1',AT+350_000_001))
        self.robots['tb1'].cancel_requested=True
        self.issue(c,at=AT+1)
        revoked=self.current(self.client,'tb1',AT+1)
        self.assertIsNone(revoked.active_uuid)
        action=relay.ActionSource()
        action.status('navigate',{UUID:2},AT)
        self.assertFalse(action.admits('smoother',AT+2,AT+2,.25,revoked))
        self.robots['tb1'].cancel_requested=False
        self.ns=140*NS
        self.assertIsNone(self.issue(c,at=AT+2)['action'])

    def test_version_witness_and_order_match(self):
        clock = dict(id='exact-ros-ns-v2',scope='permit_issue_request_expiry',
                     runner='local-runs/offline/clock-coordinator.py')
        with TemporaryDirectory() as td:
            ready,order = Path(td)/'ready',Path(td)/'workorder'
            ready.write_text(json.dumps(dict(case_relative_phase='local-runs/offline/slot',
                                             exp08_clock=clock)))
            self.node.create_timer = self.node.create_publisher = Mock()
            with patch.dict(os.environ, EXP02_READY=str(ready),EXP02_WORKORDER=str(order)):
                order.write_text(json.dumps(dict(exp08_clock=dict(clock,id='mismatch'))))
                with self.assertRaises(ValueError):
                    self.v2.install(self.node,self.startup,17,'C1')
                order.write_text(json.dumps(dict(exp08_clock=clock)))
                sink=self.node.record
                self.v2.install(self.node,self.startup,17,'C1')
                witness=sink.call_args.args[0]
                self.assertEqual(witness['clock_scope'],clock['scope'])
                self.assertEqual(witness['clock_revision'],clock['id'])
                self.assertEqual(witness['revision'],VERSION)


if __name__=='__main__':
    unittest.main()
