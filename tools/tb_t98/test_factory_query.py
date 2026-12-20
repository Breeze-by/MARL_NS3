"""Exercise only short-lived fixture processes, never a Gazebo server."""
from io import BytesIO
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

from . import factory_query as factory


ARGS = ['model','-w','fixture','-m','tb3','-i']


class FactoryQueryTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.case = Path(tmp.name)
        self.gz = self.case/'fixture'
        config = patch.multiple(factory,GZ=str(self.gz),TIMEOUT_S=.25)
        config.start()
        self.addCleanup(config.stop)
        (self.case/'effective_world.sdf').write_text('<sdf><world name="fixture"/></sdf>')

    def invoke(self, program):
        self.gz.write_text('#!/usr/bin/python3 -B\nimport os,sys,time\n'+program)
        self.gz.chmod(0o700)
        out, err = BytesIO(), BytesIO()
        begin = time.monotonic_ns()
        code = factory.query(self.case,[str(self.gz),*ARGS],out,err)
        self.fence = dict(world_name='fixture',command=['gz',*ARGS],model_name='tb3',
                          request='entity_info',response_model_name='tb3',returncode=code,
                          pid=os.getpid(),started_monotonic_ns=begin,exited_monotonic_ns=time.monotonic_ns())
        self.rows = [json.loads(line) for line in (self.case/factory.TRACE).read_text().splitlines()]
        for row in self.rows:
            with self.assertRaises(ChildProcessError):
                os.waitpid(row['pid'],os.WNOHANG)
        for name, stream in [('stdout',out),('stderr',err)]:
            (self.case/f'startup-factory-fence.{name}').write_bytes(stream.getvalue())
        return code, out.getvalue(), err.getvalue()

    def test_timeout_reaped_then_fresh_reply(self):
        code, out, err = self.invoke('''
if not os.path.exists(__file__+'.once'):
    open(__file__+'.once','x').close()
    os.write(1,b'partial')
    os.write(2,b'waiting')
    time.sleep(5)
print('name: "tb3"')
print('link {')
print('  name: "tb3::link"')
print('}')
''')
        self.assertEqual((code,err),(0,b''))
        self.assertTrue(out.startswith(b'name: "tb3"'))
        self.assertEqual((self.case/'startup-factory-query-1.stdout').read_bytes(),b'partial')
        self.assertEqual((self.case/'startup-factory-query-1.stderr').read_bytes(),b'waiting')
        result = factory.verify(self.case,self.fence)
        first, second = result['attempts']
        self.assertTrue(first['timed_out'])
        self.assertLessEqual(first['reaped_ns'],second['begin_ns'])
        for change in (dict(world_name='wrong'),dict(pid=first['pid']),dict(exited_monotonic_ns=0)):
            with self.assertRaises(ValueError):
                factory.verify(self.case,dict(self.fence,**change))
        first['timed_out'] = False
        (self.case/factory.TRACE).write_text(json.dumps(first)+'\n'+json.dumps(second)+'\n')
        with self.assertRaises(ValueError):
            factory.verify(self.case,self.fence)

    def test_second_timeout_stops(self):
        self.assertEqual(self.invoke('time.sleep(5)'),(124,b'',b''))
        self.assertEqual([r['timed_out'] for r in self.rows],[True,True])

    def test_child_error_is_not_retried(self):
        self.assertEqual(self.invoke("sys.stderr.write('Unable'); sys.exit(2)"),(2,b'',b'Unable'))
        self.assertEqual(len(self.rows),1)

    def test_wrong_model_is_left_for_original_fence_to_reject(self):
        self.assertEqual(self.invoke("""print('name: "tb2"')"""),(0,b'name: "tb2"\n',b''))
        self.assertEqual(len(self.rows),1)
        with self.assertRaises(ValueError):
            factory.verify(self.case,self.fence)

    def test_other_commands_pass_through(self):
        args = ['model','-w','fixture','-m','tb1','-i']
        with patch('sys.argv',['gz',*args]),patch.object(os,'execv',side_effect=SystemExit) as execute:
            with self.assertRaises(SystemExit):
                factory.main()
            execute.assert_called_once_with(str(self.gz),[str(self.gz),*args])
