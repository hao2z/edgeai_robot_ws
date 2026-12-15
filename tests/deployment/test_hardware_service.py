"""Driver ownership checks without connecting to physical robots."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scripts.deployment import hardware_service as service


class HardwareServiceTest(unittest.TestCase):
    def invoke(self, action, state, controller='official'):
        with tempfile.TemporaryDirectory() as directory:
            output = io.StringIO()
            with patch.object(Path, 'home', return_value=Path(directory)), \
                    patch('getpass.getuser', return_value='grumpy'), \
                    patch.object(service.os, 'uname', return_value=SimpleNamespace(nodename='grumpy')), \
                    patch.object(service.sys, 'argv', ['hardware_service.py', action, 'grumpy', controller]), \
                    patch.object(service, 'status', return_value=state), \
                    patch.object(service.subprocess, 'Popen') as launch, \
                    patch.object(service.os, 'kill') as kill, contextlib.redirect_stdout(output):
                result = service.main()
                return result, json.loads(output.getvalue()), launch.call_count, kill.call_count

    def test_existing_complete_stack_is_not_started_twice(self):
        result, response, launches, kills = self.invoke('start', {
            'processes': [{'pid': 12, 'kind': 'launcher'}], 'owned_launcher': None, 'missing': []})
        self.assertEqual((result, launches, kills), (0, 0, 0))
        self.assertEqual(response['operation'], 'already_running')

    def test_partial_stack_is_reported_without_duplicate_drivers(self):
        result, response, launches, kills = self.invoke('start', {
            'processes': [{'pid': 12, 'kind': 'lidar'}], 'owned_launcher': None, 'missing': ['odometry']})
        self.assertEqual((result, launches, kills), (1, 0, 0))
        self.assertEqual(response['operation'], 'partial_existing_stack')

    def test_closed_loop_selection_cannot_take_over_a_running_official_adapter(self):
        result, response, launches, kills = self.invoke('start', {
            'processes': [{'pid': 12, 'kind': 'velocity_adapter'}], 'controller': 'official',
            'owned_launcher': None, 'missing': []}, controller='closed_loop')
        self.assertEqual((result, launches, kills), (1, 0, 0))
        self.assertEqual(response['operation'], 'controller_conflict')

    def test_owned_controller_is_stopped_for_switch(self):
        owner = {'pid': 12, 'kind': 'launcher', 'start': '100'}
        old = {'processes': [owner], 'owned_launcher': owner, 'missing': [], 'controller': 'official'}
        empty = {'processes': [], 'owned_launcher': None, 'missing': ['odometry']}
        with patch.object(service, 'status', side_effect=[old, empty]), patch.object(service.os, 'kill') as kill:
            result = service.stop_owned(Path('.'), old)
        kill.assert_called_once_with(12, service.signal.SIGTERM)
        self.assertEqual(result['operation'], 'stopped')

    def test_startup_waits_until_all_drivers_appear(self):
        launcher = {'pid': 12, 'kind': 'launcher'}
        partial = {'processes': [launcher], 'missing': ['odometry'], 'controller': None}
        ready = {'processes': [launcher], 'missing': [], 'controller': 'closed_loop'}
        with patch.object(service, 'status', side_effect=[partial, ready]), patch.object(service.time, 'sleep'):
            self.assertEqual(service.wait_started(Path('.'), 12, 'closed_loop')['operation'], 'started')

    def test_incomplete_startup_is_failure(self):
        partial = {'processes': [{'pid': 12, 'kind': 'launcher'}], 'missing': ['odometry'], 'controller': None}
        with patch.object(service, 'status', return_value=partial):
            self.assertEqual(service.wait_started(Path('.'), 12, 'closed_loop', timeout=0)['operation'], 'startup_timeout')

    def test_default_start_replaces_owned_official_or_partial_stack(self):
        for missing in ([], ['camera']):
            with self.subTest(missing=missing), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                launcher = root / 'robot_startup/robot_start.sh'
                launcher.parent.mkdir()
                launcher.write_text('#!/bin/bash\n')
                owner = {'pid': 12, 'kind': 'launcher', 'start': '100'}
                child = {'pid': 13, 'kind': 'launcher', 'start': '200'}
                old = {'processes': [owner], 'owned_launcher': owner,
                       'missing': missing, 'controller': 'official'}
                empty = {'processes': [], 'owned_launcher': None, 'missing': ['camera']}
                ready = {'processes': [child], 'owned_launcher': child,
                         'missing': [], 'controller': 'closed_loop'}
                output = io.StringIO()
                with patch.object(Path, 'home', return_value=root), \
                        patch('getpass.getuser', return_value='grumpy'), \
                        patch.object(service.os, 'uname', return_value=SimpleNamespace(nodename='grumpy')), \
                        patch.object(service.sys, 'argv', ['hardware_service.py', 'start', 'grumpy', 'closed_loop']), \
                        patch.object(service, 'status', side_effect=[old, old, empty, ready]), \
                        patch.object(service, 'processes', return_value=[child]), \
                        patch.object(service, 'closed_loop_bridge', return_value='/project/bridge'), \
                        patch.object(service, 'prewarm', return_value='ok') as warm, \
                        patch.object(service.subprocess, 'Popen', return_value=SimpleNamespace(pid=13)) as launch, \
                        patch.object(service.os, 'kill') as kill, \
                        patch.object(service.time, 'sleep'), contextlib.redirect_stdout(output):
                    result = service.main()
                self.assertEqual(result, 0)
                response = json.loads(output.getvalue())
                self.assertEqual((response['operation'], response['prewarm']), ('started', 'ok'))
                kill.assert_called_once_with(12, service.signal.SIGTERM)
                self.assertEqual(launch.call_count, 1)
                # Prewarm runs before (never concurrently with) the launcher's modules.
                self.assertEqual(warm.call_count, 1)
                record = json.loads((root / '.local/state/TeamPlaceHolder/hardware/launcher.json').read_text())
                self.assertEqual((record['pid'], record['start']), (13, '200'))

    def test_project_wrapper_clears_public_cuda_override(self):
        with tempfile.TemporaryDirectory() as directory:
            home = Path(directory)
            root = home / 'team_code/TeamPlaceHolder'
            root.mkdir(parents=True)
            (root / 'deploy-state.json').write_text(json.dumps({'phase': 'ready'}))
            (root / 'robot-identity.json').write_text(json.dumps({'robot': 'robot4'}))
            official = home / 'robot_bridge_ws/src/robot_odometry/robot_odometry/odometry_node.py'
            official.parent.mkdir(parents=True)
            official.write_text('# official odometry\n')
            with patch.object(Path, 'home', return_value=home):
                bridge = Path(service.closed_loop_bridge())
            wrapper = (bridge / 'scripts/velocity_adapter.py').read_text()
            self.assertIn('unset CONDA_OVERRIDE_CUDA; source ', wrapper)
            self.assertIn('--robot robot4 --enable-motors', wrapper)
            odometry = bridge / 'src/robot_odometry/robot_odometry/odometry_node.py'
            self.assertEqual(odometry.resolve(), official.resolve())

    def test_prewarm_uses_launcher_environment_and_never_blocks_startup(self):
        launcher = Path('/home/robot/robot_startup/robot_start.sh')
        environment = {'PATH': '/x'}
        with patch.object(service.subprocess, 'run', return_value=SimpleNamespace(returncode=0, stderr=b'')) as run:
            self.assertEqual(service.prewarm(launcher, environment), 'ok')
        command = run.call_args.args[0]
        self.assertEqual(command[-1], str(launcher))
        self.assertIn('robot.env', command[2])
        self.assertIn('pixi run --frozen true', command[2])
        self.assertIs(run.call_args.kwargs['env'], environment)
        timeout = service.subprocess.TimeoutExpired('pixi', 1)
        with patch.object(service.subprocess, 'run', side_effect=timeout):
            self.assertEqual(service.prewarm(launcher, environment), 'timeout')
        with patch.object(service.subprocess, 'run', return_value=SimpleNamespace(returncode=1, stderr=b'lock')):
            self.assertEqual(service.prewarm(launcher, environment), 'failed: lock')

    def test_manually_started_stack_is_not_stopped(self):
        result, response, launches, kills = self.invoke('stop', {
            'processes': [{'pid': 12, 'kind': 'launcher'}], 'owned_launcher': None, 'missing': []})
        self.assertEqual((result, launches, kills), (1, 0, 0))
        self.assertEqual(response['operation'], 'not_owned')

    def test_pid_reuse_does_not_transfer_ownership(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'launcher.json').write_text(json.dumps({'pid': 12, 'start': '100', 'log': 'old.log'}))
            with patch.object(service, 'processes', return_value=[{'pid': 12, 'kind': 'launcher', 'start': '200'}]):
                self.assertIsNone(service.status(root)['owned_launcher'])


if __name__ == '__main__':
    unittest.main()
