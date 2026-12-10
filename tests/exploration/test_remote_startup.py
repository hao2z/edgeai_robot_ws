"""Preflight checks never start processes other than the fixed SSH status call."""
import contextlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import HTTPError, URLError

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts/remote'))
import check_runtime
import ssh_client


class RemoteStartupTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        (self.root/'runtime').mkdir()
        self.token = self.root/'runtime/r1-bridge.key'
        self.token.write_text('test-secret')
        self.cache = self.root/'bridge'
        self.cache.mkdir()
        self.binary = self.cache/'zenoh-bridge-ros2dds'
        self.binary.write_text('test binary; never execute')
        self.binary.chmod(0o755)
        self.ssh = self.enter(patch.object(ssh_client.shutil, 'which', side_effect=lambda name: '/windows/ssh.exe' if name == 'ssh.exe' else '/usr/bin/ssh'))
        self.run = self.enter(patch.object(check_runtime.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0,
            json.dumps(dict(built=True, running=False, logs_running=True)), '')))
        self.health = self.enter(patch.object(check_runtime, 'http_health', return_value='authenticated health OK'))

    def enter(self, patcher):
        value = patcher.start()
        self.addCleanup(patcher.stop)
        return value

    def check(self):
        return check_runtime.check_runtime(self.root, bridge_cache=self.cache)

    def test_success_prefers_windows_ssh_and_only_runs_fixed_status(self):
        self.assertTrue(self.check()['ok'])
        self.run.assert_called_once()
        command = self.run.call_args.args[0]
        self.assertEqual(command[0], '/windows/ssh.exe')
        self.assertEqual(command[-2:], ['r1', 'python3 ~/edgeai-coordinator/scripts/coordinator_ctl.py status'])
        self.assertIn('BatchMode=yes', command)
        self.assertIn('StrictHostKeyChecking=yes', command)
        self.assertGreater(self.run.call_args.kwargs['timeout'], 0)
        self.health.assert_called_once()
        self.assertEqual(self.health.call_args.args[:3], ('130.237.11.123', 18989, 'test-secret'))
        self.assertTrue(0 < self.health.call_args.args[3] <= 5.)

    def test_posix_ssh_fallback_and_missing_client(self):
        self.ssh.side_effect = lambda name: '/usr/bin/ssh' if name == 'ssh' else None
        self.assertTrue(self.check()['ok'])
        self.assertEqual(self.run.call_args.args[0][0], '/usr/bin/ssh')
        self.ssh.side_effect = lambda _: None
        self.run.reset_mock()
        result = self.check()
        self.assertFalse(result['ok'])
        self.assertIn('SSH client unavailable', str(result))
        self.run.assert_not_called()

    def test_explicit_windows_ssh_without_path_lookup(self):
        executable = '/windows/OpenSSH/ssh.exe'
        self.ssh.side_effect = lambda name: executable if name == executable else None
        with patch.dict(os.environ, EDGEAI_R1_SSH=executable):
            self.assertTrue(self.check()['ok'])
            self.ssh.assert_called_once_with(executable)
            self.assertEqual(self.run.call_args.args[0][0], executable)
            self.run.reset_mock()
            self.ssh.return_value = None
            self.ssh.side_effect = None
            self.assertIn('EDGEAI_R1_SSH is not executable', str(self.check()))
            self.run.assert_not_called()

    def test_reports_all_missing_local_assets_without_installing(self):
        self.binary.unlink()
        self.token.unlink()
        result = self.check()
        self.assertFalse(result['ok'])
        self.assertEqual([c['name'] for c in result['checks'] if not c['ok']],
                         ['bridge_binary', 'bridge_token', 'http_health'])
        self.health.assert_not_called()

    @unittest.skipIf(os.name == 'nt', 'POSIX executable permission')
    def test_binary_must_be_executable(self):
        self.binary.chmod(0o600)
        self.assertFalse(self.check()['checks'][0]['ok'])

    def test_empty_and_invalid_token_do_not_send_http(self):
        for value in ['', 'abc\ndef', 'abc\x00', '\u79d8\u5bc6']:
            with self.subTest(value=value):
                self.token.write_text(value, encoding='utf-8')
                self.assertFalse(self.check()['ok'])
        self.health.assert_not_called()

    def test_invalid_remote_states_and_non_json(self):
        for status in [dict(built=False, running=True, logs_running=False, session='busy-session'),
                       {}, [], dict(built=1, running=0, logs_running=1)]:
            with self.subTest(status=status):
                self.run.return_value.stdout = json.dumps(status)
                self.assertFalse(self.check()['ok'])
        self.run.return_value.stdout = 'not JSON'
        self.assertIn('valid JSON', str(self.check()))

    def test_busy_session_and_build_failure_are_explained(self):
        self.run.return_value.stdout = json.dumps(dict(built=False, running=True,
            logs_running=False, session='busy-session'))
        message = str(self.check())
        for expected in ['not built', 'busy-session', 'HTTP service is not running']:
            self.assertIn(expected, message)

    def test_ssh_failures_and_timeout_are_reported_without_token(self):
        self.run.return_value.returncode = 255
        self.run.return_value.stderr = 'Permission denied test-secret'
        result = self.check()
        self.assertIn('Permission denied', str(result))
        self.assertNotIn('test-secret', str(result))
        self.run.side_effect = subprocess.TimeoutExpired('ssh', 15)
        self.assertIn('timed out', str(self.check()))

    def test_http_auth_failure_and_connection_failure(self):
        self.health.side_effect = HTTPError('http://r1/health', 401, 'Unauthorized', {}, io.BytesIO())
        result = self.check()
        self.assertFalse(result['ok'])
        self.assertIn('bridge token rejected', str(result))
        self.health.assert_called_once()
        self.health.side_effect = URLError('connection refused')
        with patch.object(check_runtime.time, 'monotonic', side_effect=[0., 0., 6.]):
            self.assertIn('connection refused', str(self.check()))

    def test_http_startup_race_retries_then_succeeds_within_budget(self):
        elapsed = [0.]
        self.health.side_effect = [URLError('connection refused'), 'authenticated health OK']
        with patch.object(check_runtime.time, 'monotonic', side_effect=lambda: elapsed[0]), \
                patch.object(check_runtime.time, 'sleep', side_effect=lambda seconds: elapsed.__setitem__(0, elapsed[0]+seconds)):
            self.assertTrue(self.check()['ok'])
        self.assertEqual(self.health.call_count, 2)
        self.assertEqual(elapsed[0], .25)

    def test_persistent_connection_failure_has_finite_total_wait(self):
        elapsed = [0.]
        self.health.side_effect = URLError('connection refused')
        with patch.object(check_runtime.time, 'monotonic', side_effect=lambda: elapsed[0]), \
                patch.object(check_runtime.time, 'sleep', side_effect=lambda seconds: elapsed.__setitem__(0, elapsed[0]+seconds)):
            self.assertFalse(self.check()['ok'])
        self.assertEqual(elapsed[0], 5.)
        self.assertLessEqual(self.health.call_count, 21)

    def test_health_uses_bearer_without_proxy_and_requires_ok_true(self):
        with patch.object(check_runtime, 'build_opener') as opener:
            response = opener.return_value.open.return_value.__enter__.return_value
            response.status = 200
            response.read.return_value = b'{"ok":true}'
            self.assertIn('health OK', REAL_HTTP_HEALTH('r1', 18989, 'test-secret', 3))
            call = opener.return_value.open.call_args
            self.assertEqual(call.args[0].get_header('Authorization'), 'Bearer test-secret')
            self.assertEqual(call.kwargs['timeout'], 3)
            self.assertEqual(opener.call_args.args[0].proxies, {})
            for payload in [b'{"ok":false}', b'[]', b'broken']:
                response.read.return_value = payload
                with self.assertRaises(ValueError):
                    REAL_HTTP_HEALTH('r1', 18989, 'test-secret', 3)

    def test_cli_json_and_failure_exit_code(self):
        self.binary.unlink()
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = check_runtime.main(['--root', str(self.root), '--bridge-cache', str(self.cache), '--json'])
        self.assertEqual(code, 1)
        self.assertFalse(json.loads(output.getvalue())['ok'])

    def test_cli_success_and_rejects_unsafe_or_unbounded_arguments(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(check_runtime.main(['--root', str(self.root),
                '--bridge-cache', str(self.cache)]), 0)
        self.assertIn('OK coordinator:', output.getvalue())
        self.run.reset_mock()
        for args in [['--ssh-host=--proxy'], ['--host', 'r1/path'],
                     ['--timeout', 'nan'], ['--timeout', '0'], ['--log-port', '65536']]:
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                check_runtime.main(args)
            self.assertEqual(error.exception.code, 2)
        self.run.assert_not_called()


REAL_HTTP_HEALTH = check_runtime.http_health


if __name__ == '__main__':
    unittest.main()
