"""No simulation. Only the isolated order test needs local navigation inputs."""
from contextlib import redirect_stdout
from io import StringIO
import os
from pathlib import Path
import runpy
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import baseline as release
from .baseline import batch, read, run


class BaselineTests(unittest.TestCase):
    def test_only_f1a2c0(self):
        for case in ('d1f0a2','d1f1a1','d1f1a2c2'):
            with self.subTest(case=case), self.assertRaises(ValueError):
                release.schedule('tbtest', [(case, 4, 5)])
        manifest = release.schedule('tbtest', [('r10f1a2', 4, 5)])
        self.assertEqual(manifest['transport'], 'gateway-isolated-v2')
        self.assertEqual(manifest['robot_domains'], {'tb1':93,'tb2':94,'tb3':95})
        slot, = manifest['slots']
        self.assertEqual((slot['frontier_variant'], slot['assignment_variant'],
                          slot['coordination_variant']), ('F1','A2','C0'))
        self.assertNotEqual(manifest, batch.schedule('tbtest', [('r10f1a2', 4, 5)]))

    def test_seal_and_mount(self):
        root = release.REPO/'local-runs'
        template = read(release.TEMPLATE)
        self.assertIsNone(template['root_review'])
        self.assertEqual(template['status'], 'WAFFLE_F1_A2_C0_TEMPLATE')
        with TemporaryDirectory(dir=root,prefix='tbv-') as tmp:
            task = Path(tmp)
            task.rmdir()

            def observer(cmd, log):
                self.assertIn('--build-only', cmd)
                self.assertIn('--world-plugin', cmd)
                self.assertIn('--server-stop', cmd)
                (task/'observe'/release.LIBRARY).write_text('test fixture')
                (task/'observe'/release.STOP_LIBRARY).write_text('test fixture')

            artifacts = [task/key for key in release.motion_build.BINDINGS]

            def build_slam(directory):
                (directory/'slam').mkdir()
                (directory/'motion').mkdir()
                for path in artifacts:
                    path.write_text(path.name)

            with (patch.object(batch.layouts,'original_invoke', observer),
                  patch.object(release.motion_build, 'build', build_slam),
                  patch.object(release.base,'invoke',side_effect=AssertionError('No launch')),
                  redirect_stdout(StringIO())):
                release.plan(task, release.schedule(task.name, [('b1f1a2', 43, 67)], period_s=2))
            slot, = read(task/'plan.json')['slots']
            order = read(task/'prepared/b1f1a2.json')
            ready = order['ready']
            self.assertEqual(order['slot']['physical_path'], 'A1')
            self.assertTrue(order['slot']['hold_applicable'])
            self.assertEqual(order['slot']['expected_ros_delay'], dict(condition='D0', one_way_wall_ms=0))
            business = release.REPO/ready['tb_t98']['business_config']
            config = read(business)
            self.assertEqual(set(config), {'robots','exp05_maps','network','exp02','tb_t98'})
            self.assertEqual(config['exp05_maps'], ready['exp05_maps'])
            self.assertEqual(config['network'], dict(session_id=67))
            self.assertEqual(config['exp02'], dict(phase='tb_compare'))
            safety = dict(motion_revision=release.MOTION, decision_period_s=2, static_tf=release.STATIC_TF)
            self.assertEqual(ready['tb_t98']['startup_contract']['first_decision_ns'],22_000_000_000)
            self.assertEqual(read(task/'scenes/b1f1a2.json')['maximum_decisions'],59)
            self.assertEqual(ready['exp02']['native_contact_backend'], release.BACKEND)
            self.assertEqual(config['tb_t98'], dict(transport='gateway-isolated-v2', **safety,
                                                   hq_revision=release.HQ_REVISION,
                                                   robot_domains=release.ROBOT_DOMAINS))
            self.assertEqual(config['robots'], read(task/'scenes/b1f1a2.json')['robots'])
            for robot in config['robots']:
                label = robot['name']
                local = task/'prepared'/f'b1f1a2.{label}.json'
                self.assertEqual(read(local), dict(robot=robot, network=dict(session_id=67),
                    tb_t98=dict(transport=release.TRANSPORT, domain=release.ROBOT_DOMAINS[label], **safety)))
                self.assertEqual(ready['exp02']['source_bindings'][run.relative(local)], run.digest(local))
            for key in ('execution_authorized','authorized_gz01_execution','authorized_net01_execution'):
                self.assertIs(template[key], False)
                self.assertIs(ready[key], False)
            release.validate_order(task, slot, ready)
            with self.assertRaises(ValueError):
                release.validate_order(task, slot, dict(ready, tb_t98=dict(
                    ready['tb_t98'], robot_domains={'tb1':93,'tb2':93,'tb3':95})))
            for change in [dict(direct_reference=True), dict(domain_C=92), dict(domain_R=91),
                           dict(mode='B'), dict(no_fallback=False), dict(capture_central_map=False),
                           dict(ros_delay=dict(condition='D500', one_way_wall_ms=500))]:
                with self.subTest(change=change), self.assertRaises(ValueError):
                    release.validate_order(task, slot, dict(ready, network=dict(ready['network'], **change)))
            config = dict(ready['exp05_maps'], coordination_variant='C1')
            with self.assertRaises(ValueError):
                release.validate_order(task, slot, dict(ready,exp05_maps=config))
            binds = ready['exp02']['source_bindings']
            passwd = task/'passwd'
            users = passwd.read_text().splitlines()
            self.assertEqual(sum(r.split(':')[2] == '1000' for r in users),1)
            self.assertTrue(any(r.startswith('root:') for r in users))
            for path in (task/'time_controller.py',task/'t98-runner.py',release.TEMPLATE,business,passwd,*artifacts):
                self.assertEqual(binds[run.relative(path)], run.digest(path))
            self.assertIn('t98-stop-request.json',(task/'t98-runner.py').read_text())
            self.assertFalse((task/'t98-runner.py.orig').exists())

            order = task/'test-ready.json'
            run.save(order, ready)
            shim = str(task/'shim/bwrap')
            directory = '/mnt/' + ready['case_relative_phase'] + '.time-control'
            sidecar = '/mnt/net01/time_controller.py'
            cmd = [shim,'--chdir','/mnt','/usr/bin/env','-i','ROS_DOMAIN_ID=92','python3','-B',sidecar,
                   '--ack-socket',directory+'/ack.sock','--output',directory+'/coordinator.json',
                   '--session-id','67','--execution-profile',ready['network']['execution_profile']]
            with (patch.dict(os.environ, EXP02_HOST_READY=str(order), TB_SECURITY_ROOT=str(task/'.dds-test')),
                  patch('sys.argv',cmd), patch('sys.path', sys.path.copy()),
                  patch.object(os,'execv') as invoke):
                runpy.run_path(shim,run_name='__main__')
                args = invoke.call_args.args[1]
                self.assertEqual(args[1:7], ['--ro-bind',str(task/'.dds-test'),'/tmp/tb-security',
                                             '--ro-bind',str(task/'time_controller.py'),sidecar])
                self.assertIn('ROS_SECURITY_STRATEGY=Enforce', args)
                self.assertIn('ROS_SECURITY_KEYSTORE=/tmp/tb-security/92', args)
                self.assertNotIn('/etc/passwd', args)
                cmd[-3] = '68'
                with self.assertRaises(RuntimeError):
                    runpy.run_path(shim,run_name='__main__')

                cmd[:] = [shim, '--chdir', '/mnt', '/usr/bin/env', '-i', 'ROS_DOMAIN_ID=91', 'clock']
                runpy.run_path(shim,run_name='__main__')
                self.assertIn('ROS_SECURITY_KEYSTORE=/tmp/tb-security/91', invoke.call_args.args[1])
                cmd[:] = [shim, '--unshare-user', '--uid', '0', '--gid', '0', '--ro-bind', '/proc', '/proc',
                          '--chdir', '/mnt', '/usr/bin/env', '-i', 'ROS_DOMAIN_ID=92',
                          'bash', '-c', 'set -e\nexec "$@"', 'bash',
                          'python3', '-B', '/mnt/net01/boot_network.py', '--ready', '/mnt/'+run.relative(order)]
                runpy.run_path(shim,run_name='__main__')
                self.assertEqual(invoke.call_args.args[0], '/usr/bin/bwrap')
                args = invoke.call_args.args[1]
                self.assertEqual(args[2:8], ['--uid','1000','--gid','1000','--proc','/proc'])
                self.assertEqual(args[args.index('/mnt/net01/boot_network.py')-1],
                                 '/mnt/tools/tb_t98/display_boot.py')
                mounts = {args[i+1]: args[i+2] for i, arg in enumerate(args) if arg == '--ro-bind'}
                self.assertEqual(mounts[str(task/'.dds-test')], '/tmp/tb-security')
                self.assertEqual(mounts[str(passwd)], '/etc/passwd')
                for key,target in release.motion_build.BINDINGS.items():
                    self.assertEqual(mounts[str(task/key)],target)

            # Exercise launch argument rewriting only. No process is executed.
            released = task/'shim-test.json'
            run.save(released, dict(ready, execution_authorized=True, authorized_gz01_execution=True,
                                    authorized_net01_execution=True))
            case = '/mnt/'+ready['case_relative_phase']
            env = dict(EXP02_READY=str(released), BASE01_RUN_DIR=case, NET01_MODE='A',
                       NET01_SESSION_ID='67', NET01_ROS_DELAY_WALL_MS='0', NET01_DIRECT_REFERENCE='0',
                       NET01_EXECUTION_PROFILE=ready['network']['execution_profile'],
                       NET01_NAVIGATION_SHARED_MAP_REVISION='a0-shared-navigation-active-route-v3',
                       NET01_NAVIGATION_SEED_ROUTE_REVISION='a0-approved-shared-seed-route-v1')
            launch = [str(task/'shim/ros2'), 'launch', '--noninteractive',
                      '/mnt/net01/nav2_footprint_critic_launch.py']
            with (patch.dict(os.environ, env, ROS_DOMAIN_ID='92'), patch('sys.argv', launch),
                  patch.object(os,'execv') as invoke):
                os.environ['EXP02_READY'] = str(order)
                with self.assertRaises(RuntimeError):
                    runpy.run_path(launch[0],run_name='__main__')
                os.environ['EXP02_READY'] = str(released)
                runpy.run_path(launch[0],run_name='__main__')
                self.assertEqual(invoke.call_args.args[1][3], '/mnt/'+release.LAUNCHER)
                self.assertEqual(os.environ['EXP02_READY'], '/mnt/'+run.relative(business))

            # Map the launch child's /mnt paths to the host fixture.
            env.update(EXP02_READY=str(business), BASE01_RUN_DIR=str(task/'b1f1a2'))
            python = str(task/'shim/python3')
            peer = [python, '-B', '/mnt/net01/bound_peer.py', '--scene', '/mnt/'+ready['scene_relative_phase'],
                    '--directory', env['BASE01_RUN_DIR'], '--session-id', '67',
                    '--execution-profile', env['NET01_EXECUTION_PROFILE']]
            relay = [python, '-B', '/mnt/net01/shared_navigation_map.py', '--relay']
            poses = [float(v) for robot in ready['common_start_xy_yaw'] for v in robot]
            merge = [python, '-B', '/mnt/net01/shared_navigation_map.py', '-p', 'map_poses:='+str(poses)]
            for command in (peer, merge):
                with (patch.dict(os.environ, env, ROS_DOMAIN_ID='91'), patch('sys.argv', command),
                      patch.object(os,'execv') as invoke):
                    runpy.run_path(python,run_name='__main__')
                    argv = invoke.call_args.args[1]
                    self.assertEqual(argv[:5], ['/usr/bin/python3','-B','/mnt/tools/tb_t98/endpoint.py',
                                                'central','/usr/bin/python3'])
                    if command is peer:
                        self.assertEqual(argv[argv.index('--scene')+1], str(business))
                        self.assertEqual(argv[5:7], ['-B','/mnt/tools/tb_t98/transport_qos.py'])
                    else:
                        self.assertEqual(argv[5:], merge[1:])
                with (patch.dict(os.environ, env, ROS_DOMAIN_ID='92'),
                      patch('sys.argv', command), patch.object(os,'execv'), self.assertRaises(RuntimeError)):
                    runpy.run_path(python,run_name='__main__')
            with (patch.dict(os.environ, env, ROS_DOMAIN_ID='91'), patch('sys.argv', relay),
                  patch.object(os,'execv'), self.assertRaises(RuntimeError)):
                runpy.run_path(python,run_name='__main__')
            with (patch.dict(os.environ, env, ROS_DOMAIN_ID='91', EXP02_READY=str(released)),
                  patch('sys.argv', peer), patch.object(os,'execv'), self.assertRaises(RuntimeError)):
                runpy.run_path(python,run_name='__main__')

    def test_stop_witness(self):
        slot = dict(identity='b1f1a2', session=73,decision_period_s=5)
        window = dict(end=94.65)
        request = dict(session_id=73,pid=51,bound_ns=94_650_000_000,requested_ns=21)
        retired = dict(request,slot_ns=95_000_000_000)
        final = dict(session_id=73,attempt_entry_barrier=dict(next_slot_ns=retired['slot_ns'], retired=retired))
        with patch.object(release, 'read', return_value=dict(final=final)), self.assertRaises(ValueError):
            release.stop_evidence(Path(), slot, 't98_reached', window)
        final['exp08_stop_revision'] = release.STOP
        with patch.object(release, 'read', side_effect=[dict(final=final),request]):
            proof = release.stop_evidence(Path(), slot, 't98_reached', window)
            self.assertEqual(proof['retired'], retired)
        with patch.object(release, 'read', return_value=dict(final=final)), self.assertRaises(ValueError):
            release.stop_evidence(Path(), slot, 'simulation_budget', dict(end=140.))
