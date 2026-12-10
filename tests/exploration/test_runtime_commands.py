"""Lifecycle requests return promptly and retain results across HTTP retries."""
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/remote'))
from log_service import Commands


class RuntimeRequests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(); self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.run = self.root/'session-A'; self.run.mkdir()
        (self.run/'mission-runtime.json').write_text(json.dumps(dict(
            fleet=dict(localization_robots=['robot1','robot2','robot3','robot4']))))
        self.commands = Commands(self.root)

    def wait(self, job):
        deadline = time.monotonic()+3
        while job['status'] == 'running' and time.monotonic()<deadline:
            time.sleep(.01)
            job = self.commands.dispatch(dict(session='session-A', operation='runtime_status', job_id=job['job_id']))
        return job

    def test_activation_is_async_idempotent_and_disable_is_explicit(self):
        release = threading.Event(); self.addCleanup(release.set)
        def execute(args, **kwargs):
            if 'robot_control.py' in args[1]: release.wait(2)
            return SimpleNamespace(returncode=0, stdout='{}')
        with patch('runtime_commands.subprocess.run', side_effect=execute) as call:
            body=dict(session='session-A',operation='runtime',command='disable',robots=['robot4'],job_id='a'*32)
            job=self.commands.dispatch(body)
            self.assertEqual(job['status'],'running')
            self.assertEqual(self.commands.dispatch(body)['job_id'],job['job_id'])
            release.set()
            self.assertEqual(self.wait(job)['status'],'succeeded')
            self.assertEqual(call.call_count,2)
            self.assertIn('--disable',call.call_args.args[0])

    def test_restart_routes_to_navigation_without_changing_membership_ledger(self):
        ledger=self.run/'enabled-robots.json'
        ledger.write_text('["robot1"]')
        with patch('runtime_commands.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout='{}')) as call:
            result=self.wait(self.commands.dispatch(dict(session='session-A',operation='runtime',
                command='restart_navigation',robots=['robot1'])))
            self.assertEqual(result['status'],'succeeded')
            self.assertIn('--restart-navigation',call.call_args.args[0])
            self.assertEqual(json.loads(ledger.read_text()),['robot1'])

    def test_invalid_robot_and_command_are_rejected(self):
        for command, robots in [('enable',['robot5']), ('enable',[]), ('shell',[]), ('start_mapping',['robot1'])]:
            with self.assertRaises(ValueError):
                self.commands.dispatch(dict(session='session-A',operation='runtime',command=command,robots=robots))

    def test_session_mismatch_blocks_runtime_operation(self):
        with patch('runtime_commands.subprocess.run',return_value=SimpleNamespace(returncode=1,stdout='wrong session')) as call:
            job=self.commands.dispatch(dict(session='session-A',operation='runtime',command='start_mapping'))
            result=self.wait(job)
            self.assertEqual(result['status'],'failed')
            self.assertIn('wrong session',result['error'])
            self.assertEqual(call.call_count,1)

    def test_plan_activation_does_not_block_plan_status_lock(self):
        release=threading.Event();self.addCleanup(release.set)
        def callback():
            release.wait(2)
            return dict(status='confirmed')
        job=self.commands.runtime_commands.submit_confirmation(self.run,'b'*32,callback)
        self.assertTrue(self.commands.lock.acquire(timeout=.1));self.commands.lock.release()
        release.set()
        self.assertEqual(self.wait(job)['result']['status'],'confirmed')


if __name__ == '__main__': unittest.main()
