"""Default hardware startup reconciliation without network or motor commands."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from scripts.deployment import deploy_robots, robot_hardware as hardware


class HardwareStartupTest(unittest.TestCase):
    profile = {'name': 'grumpy', 'username': 'grumpy', 'host': 'test-host'}

    def deployment(self, phase='ready', digest='current', ok=True):
        return {'robot': 'robot2', 'name': 'grumpy', 'ok': ok,
                'output': json.dumps({'phase': phase, 'source_sha256': digest})}

    def run_start(self, deployments, commands, final=None):
        if commands[-1]['ok']:
            commands = commands + [final or {'ok': True, 'missing': [], 'controller': 'closed_loop'}]
        with patch.dict(sys.modules, {'deploy_robots': deploy_robots, 'robot_hardware': hardware}), \
                patch.object(deploy_robots, 'operate', side_effect=deployments) as operate, \
                patch.object(hardware, 'execute', side_effect=commands) as execute, \
                patch.object(hardware, 'remember_host_keys') as remember, \
                patch.object(hardware.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
            result = hardware.provision_and_start('robot2', self.profile, 'secret', 'closed_loop',
                                                  Path('source.tar.gz'), 'current')
        return result, [call.args[3] for call in operate.call_args_list], \
            [call.args[3] for call in execute.call_args_list], remember.call_count

    def test_matching_source_reuses_drivers_and_checks_data(self):
        result, deployments, commands, remembered = self.run_start(
            [self.deployment()], [{'ok': True}, {'ok': True, 'operation': 'already_running'}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(result['startup_operation'], 'already_running')
        self.assertEqual(deployments, ['status'])
        self.assertEqual(commands, ['status', 'start', 'check', 'status'])
        self.assertEqual(remembered, 2)

    def test_changed_source_stops_deploys_waits_and_checks(self):
        result, deployments, commands, _ = self.run_start(
            [self.deployment(digest='old'), self.deployment('building'), self.deployment()],
            [{'ok': True}, {'ok': True, 'processes': [{'pid': 1}]}, {'ok': True},
             {'ok': True, 'operation': 'started'}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(deployments, ['status', 'deploy', 'status'])
        self.assertEqual(commands, ['status', 'status', 'stop', 'start', 'check', 'status'])

    def test_unchanged_hardware_sources_keep_running_stack_during_redeploy(self):
        old = {'robot': 'robot2', 'name': 'grumpy', 'ok': True,
               'output': json.dumps({'phase': 'ready', 'source_sha256': 'old', 'hardware_sha256': 'hw'})}
        with patch.object(deploy_robots, 'hardware_digest', return_value='hw'):
            result, deployments, commands, _ = self.run_start(
                [old, self.deployment('building'), self.deployment()],
                [{'ok': True}, {'ok': True, 'processes': [{'pid': 1}]},
                 {'ok': True, 'operation': 'already_running'}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(deployments, ['status', 'deploy', 'status'])
        self.assertEqual(commands, ['status', 'status', 'start', 'check', 'status'])

    def test_earlier_build_finishes_before_new_sources_are_deployed(self):
        result, deployments, _, _ = self.run_start(
            [self.deployment('building', 'old'), self.deployment(digest='old'),
             self.deployment('building'), self.deployment()],
            [{'ok': True}, {'ok': True}, {'ok': True}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(deployments, ['status', 'status', 'deploy', 'status'])

    def test_failed_previous_build_can_be_redeployed(self):
        result, deployments, _, _ = self.run_start(
            [self.deployment('failed', ok=False), self.deployment()],
            [{'ok': True}, {'ok': True}, {'ok': True}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(deployments, ['status', 'deploy'])

    def test_unowned_stack_is_not_overwritten(self):
        result, deployments, commands, _ = self.run_start(
            [self.deployment(digest='old')],
            [{'ok': True}, {'ok': True, 'processes': [{'pid': 1}]},
             {'ok': False, 'operation': 'not_owned'}])
        self.assertFalse(result['ok'])
        self.assertEqual(deployments, ['status'])
        self.assertEqual(commands, ['status', 'status', 'stop'])

    def test_failed_current_build_does_not_start_drivers(self):
        result, _, commands, _ = self.run_start(
            [self.deployment(digest='old'), self.deployment('building'),
             self.deployment('failed', ok=False)], [{'ok': True}, {'ok': True}])
        self.assertFalse(result['ok'])
        self.assertEqual(result['operation'], 'deployment_failed')
        self.assertEqual(commands, ['status', 'status'])

    def test_failed_start_is_not_reported_as_ready(self):
        result, _, commands, _ = self.run_start(
            [self.deployment()], [{'ok': True}, {'ok': False, 'operation': 'startup_timeout'}])
        self.assertFalse(result['ok'])
        self.assertEqual(commands, ['status', 'start'])

    def test_cold_sensors_are_retried(self):
        result, _, commands, _ = self.run_start(
            [self.deployment()], [{'ok': True}, {'ok': True},
             {'ok': False, 'missing': [], 'sensors': {'missing': ['camera']}}, {'ok': True}])
        self.assertTrue(result['ok'])
        self.assertEqual(commands, ['status', 'start', 'check', 'check', 'status'])

    def test_driver_exit_during_sensor_check_is_failure(self):
        result, _, commands, _ = self.run_start(
            [self.deployment()], [{'ok': True}, {'ok': True}, {'ok': True}],
            final={'ok': True, 'missing': ['velocity_adapter'], 'controller': None})
        self.assertFalse(result['ok'])
        self.assertEqual(result['operation'], 'driver_exited_during_check')
        self.assertEqual(commands, ['status', 'start', 'check', 'status'])

    def test_missing_data_remains_failure_after_bounded_retries(self):
        missing = {'ok': False, 'missing': [], 'sensors': {'missing': ['camera']}}
        result, _, commands, _ = self.run_start(
            [self.deployment()], [{'ok': True}, {'ok': True}, missing, missing, missing])
        self.assertFalse(result['ok'])
        self.assertEqual(commands.count('check'), 3)

    def test_unreachable_robot_does_not_trigger_deployment(self):
        result, deployments, commands, _ = self.run_start([], [{'ok': False, 'error': 'unreachable'}])
        self.assertFalse(result['ok'])
        self.assertEqual(deployments, [])
        self.assertEqual(commands, ['status'])

    def test_build_wait_has_a_deadline(self):
        with patch.object(hardware.time, 'monotonic', side_effect=[0, 1801]):
            result, deployments, commands, _ = self.run_start(
                [self.deployment('building')], [{'ok': True}])
        self.assertFalse(result['ok'])
        self.assertEqual(result['operation'], 'deployment_timeout')
        self.assertEqual(deployments, ['status'])
        self.assertEqual(commands, ['status'])

    def test_worker_exception_preserves_each_robots_result(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'hosts.json'
            config.write_text(json.dumps({'robot1': self.profile, 'robot2': self.profile}))

            def execute(robot, *_):
                if robot == 'robot1':
                    raise RuntimeError('test worker failure')
                return {'robot': robot, 'name': 'grumpy', 'ok': True, 'operation': 'already_running'}

            with patch.object(hardware, 'ROOT', root), \
                    patch.object(hardware.sys, 'argv', ['robot_hardware.py', 'status', '--config', str(config)]), \
                    patch.object(hardware.sys, 'stdin', io.StringIO('{}')), \
                    patch.object(hardware, 'execute', side_effect=execute), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(hardware.main(), 1)
            results = {path.stem: json.loads(path.read_text())
                       for path in (root / 'runtime/robot-hardware').glob('*/*.json')}
            self.assertFalse(results['robot1']['ok'])
            self.assertIn('test worker failure', results['robot1']['error'])
            self.assertTrue(results['robot2']['ok'])


if __name__ == '__main__':
    unittest.main()
