"""Local HTTP integration tests; actual plan/map validation, mocked LLM only."""
import contextlib
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/remote'))
from log_service import Commands, Conflict, server
from remote_console import Client, Editor, main, safe_text, show_plan

spec = importlib.util.spec_from_file_location('remote_test_engine', ROOT / 'scripts/llm/task2b-console.py')
engine = importlib.util.module_from_spec(spec)
spec.loader.exec_module(engine)


class FleetContextTest(unittest.TestCase):
    def test_confirmed_activation_is_not_reported_as_an_undispatched_plan(self):
        folder=self.run/'task2b-round-1';folder.mkdir();request_id='a'*32
        (folder/'inference.jsonl').write_text(json.dumps(dict(instruction='Enable robot4',
            request_id=request_id,content='{"enable_robots":["robot4"],"tasks":[]}'))+'\n')
        (folder/('task2b-request-'+request_id+'.json')).write_text(json.dumps(dict(
            instruction='Enable robot4',status='confirmed')))
        outcome=list(engine.previous_turns(self.run))[0][2]
        self.assertEqual(outcome['status'],'confirmed')
        self.assertEqual(outcome['request_status'],'confirmed')

    def test_validation_error_reaches_the_next_instruction_history(self):
        folder=self.run/'task2b-round-1';folder.mkdir()
        (folder/'inference.jsonl').write_text(json.dumps(dict(instruction='Robot4 rescues target4',
            content='{}',error='radius_m must be positive and finite'))+'\n')
        turns=list(engine.previous_turns(self.run))
        self.assertIn('radius_m must be positive',turns[0][2]['error'])
        messages=engine.history_messages(turns,'Try that assignment again')
        self.assertIn('radius_m must be positive',messages[-1]['content'])

    def test_unreachable_server_and_refusals_are_not_replayed_as_turns(self):
        # A refusal or missing reply in history made the model refuse
        # "robot1 rescues target 4" deterministically on R1.
        folder=self.run/'task2b-round-1';folder.mkdir()
        rows=[dict(instruction='robot1 rescues target 4',content='',
                   error='<urlopen error [Errno 111] Connection refused>'),
              dict(instruction='robot1 rescues target 4',
                   content='{"tasks":[],"error":"specific unsupported requirement"}',
                   error='Instruction cannot be executed: specific unsupported requirement'),
              dict(instruction='Robot4 rescues target3',
                   content='{"tasks":[{"target_id":3,"requires_success":[]}]}')]
        (folder/'inference.jsonl').write_text('\n'.join(map(json.dumps,rows))+'\n')
        turns=list(engine.previous_turns(self.run))
        self.assertEqual([t[0] for t in turns],['Robot4 rescues target3'])
        messages=engine.history_messages(turns,'robot1 rescues target1')
        self.assertNotIn('unsupported',json.dumps(messages))
        self.assertNotIn('Connection refused',json.dumps(messages))

    def test_historical_retry_reason_is_separate_from_current_running_state(self):
        self.write('coordinator-checkpoint.json',dict(session=self.run.name,stage='task2b',
            localization_ready=True,task2b_results=[dict(round=1,id='target_4',target_id=4,
                state='failed',reason='navigation timeout')]))
        self.write('task2b-active-plan.json',dict(round=1,tasks=[],states={'target_4':'running'}))
        events=[dict(phase='TASK2B_RETRY',round=1,id='target_4',target_id=4,
                     reason='navigation timeout',sim_time=15.),
                dict(phase='TASK2B_TASK',round=1,id='target_4',state='running',reason='',sim_time=16.)]
        (self.run/'mission-events.jsonl').write_text('\n'.join(json.dumps(row) for row in events))
        context=engine.fleet_context(self.run,self.settings,now=self.now)
        self.assertEqual(context['active_plan']['states']['target_4'],'running')
        self.assertEqual(context['recent_task_outcomes'][-1]['phase'],'TASK2B_RETRY')
        self.assertEqual(context['recent_task_outcomes'][-1]['reason'],'navigation timeout')
        self.assertTrue(context['session']['localization_ready'])

    def test_completed_round_failure_reason_is_not_discarded(self):
        folder=self.run/'task2b-round-1';folder.mkdir()
        (folder/'inference.jsonl').write_text(json.dumps(dict(instruction='Rescue target4',content='{"tasks":[]}'))+'\n')
        (folder/'task2b-instruction.txt').write_text('Rescue target4')
        (folder/'task2b-submitted.json').write_text('[]')
        (folder/'result.json').write_text(json.dumps(dict(states={'target_4':'blocked'},success=False,
            reason='Prerequisite task failed',paused=True)))
        outcome=list(engine.previous_turns(self.run))[0][2]
        self.assertEqual(outcome['status'],'dispatched')
        self.assertFalse(outcome['success'])
        self.assertEqual(outcome['reason'],'Prerequisite task failed')

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.run = Path(self.temp.name)
        self.now = float(int(time.time()))
        self.settings = dict(fleet=dict(localization_robots=['alpha', 'beta', 'gamma'],
            task_robots=dict(single_rescue=['alpha', 'beta'])))

    def write(self, name, value):
        (self.run/name).write_text(json.dumps(value), encoding='utf-8')
        os.utime(self.run/name, (self.now, self.now))

    def report(self, states, age=0):
        stamp = datetime.fromtimestamp(self.now-age, timezone.utc).isoformat()
        self.write('events.jsonl', dict(time=stamp, source='fleet', data=states))

    def test_missing_evidence_retains_every_registered_robot_without_availability(self):
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertEqual(list(context['robots']), ['alpha', 'beta', 'gamma'])
        self.assertEqual(context['registered_count'], 3)
        for row in context['robots'].values():
            self.assertTrue(row['registered'])
            self.assertIsNone(row['enabled'])
            self.assertIsNone(row['busy'])
            self.assertEqual(row['health'], 'unknown')
            self.assertEqual(row['pose']['status'], 'missing')
            self.assertEqual(row['assignment']['status'], 'missing')
        self.assertTrue(context['robots']['alpha']['configured_for_rescue'])
        self.assertFalse(context['robots']['gamma']['configured_for_rescue'])
        self.assertTrue(all(source['status'] == 'missing' for source in context['sources'].values()))

    def test_three_robot_activation_pose_and_assignments_are_independent(self):
        self.write('enabled-robots.json', ['gamma'])
        self.write('submission-robots.json', dict(ros_s=42., robots=dict(
            alpha=dict(pose_status='available', x=1.23456, y=2., yaw=.3),
            gamma=dict(pose_status='missing'))))
        self.report(dict(alpha='ACTIVE', beta='READY', gamma='last event: ASSIGNED'))
        context = engine.fleet_context(self.run, self.settings, now=self.now+.1)
        alpha, beta, gamma = (context['robots'][r] for r in ('alpha', 'beta', 'gamma'))
        self.assertTrue(alpha['busy'])
        self.assertFalse(beta['busy'])
        self.assertIsNone(gamma['busy'])
        self.assertIsNone(gamma['enabled'])
        self.assertTrue(gamma['activation_recorded'])
        self.assertIsNone(alpha['enabled'])  # Initial members need not be in activation ledger.
        self.assertEqual(alpha['pose']['x'], 1.235)
        self.assertEqual(alpha['pose']['ros_s'], 42.)
        self.assertEqual(beta['pose']['status'], 'missing')
        self.assertEqual(gamma['health'], 'unknown')
        self.assertIn('activation record only', gamma['activation_source'])
        self.assertEqual(context['sources']['events.jsonl']['reported_unix_s'], self.now)

    def live_report(self, robots, **overrides):
        payload = dict(stamp_ns=42_000_000_000, session_id=self.run.name,
                       observed_wall_unix_s=self.now, robots=robots)
        payload.update(overrides)
        self.write('rescue-fleet-status.json', payload)

    def live_robot(self, **overrides):
        row = dict(registered=True, enabled=True, phase='IDLE', mode='MANUAL',
                   authority_fresh=True, idle=True, goal=None, activity='idle', navigation=None)
        row.update(overrides)
        return row

    def test_live_status_prefers_observed_enabled_and_assignments_without_health_claim(self):
        self.write('enabled-robots.json', ['beta'])
        self.report(dict(alpha='READY', beta='ACTIVE', gamma='ACTIVE'))
        self.live_report(dict(
            alpha=self.live_robot(goal=dict(target_id=7, x=1.), idle=False, navigation='ACTIVE'),
            beta=self.live_robot(enabled=False, idle=False, authority_fresh=False),
            gamma=self.live_robot()))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        alpha, beta, gamma = (context['robots'][r] for r in ('alpha', 'beta', 'gamma'))
        self.assertTrue(alpha['enabled'])
        self.assertIsNone(alpha['activation_recorded'])
        self.assertTrue(alpha['busy'])
        self.assertEqual(alpha['assignment']['target_id'], 7)
        self.assertEqual(alpha['enabled_source'], 'rescue-fleet-status.json')
        self.assertFalse(beta['enabled'])
        self.assertTrue(beta['activation_recorded'])
        self.assertIsNone(beta['busy'])
        self.assertFalse(gamma['busy'])
        self.assertTrue(gamma['runtime']['authority_fresh'])
        self.assertEqual(gamma['runtime']['mode'], 'MANUAL')
        self.assertTrue(all(row['health'] == 'unknown' for row in (alpha, beta, gamma)))
        source = context['sources']['rescue-fleet-status.json']
        self.assertEqual(source['observed_wall_unix_s'], self.now)
        self.assertEqual(source['stamp_ns'], 42_000_000_000)
        self.assertEqual(source['report_age_s'], 0)

    def test_stale_future_and_missing_live_rows_cannot_reuse_log_availability(self):
        self.report(dict(alpha='READY', beta='READY', gamma='READY'))
        self.write('enabled-robots.json', ['alpha'])
        for observation in (self.now-6, self.now+1):
            with self.subTest(observation=observation):
                self.live_report(dict(alpha=self.live_robot()), observed_wall_unix_s=observation)
                context = engine.fleet_context(self.run, self.settings, now=self.now)
                self.assertEqual(context['sources']['rescue-fleet-status.json']['status'], 'stale_report')
                self.assertIsNone(context['robots']['alpha']['enabled'])
                self.assertIsNone(context['robots']['alpha']['busy'])
                self.assertTrue(context['robots']['alpha']['activation_recorded'])
        self.live_report(dict(alpha=self.live_robot(authority_fresh=False)))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertTrue(context['robots']['alpha']['enabled'])
        self.assertIsNone(context['robots']['alpha']['busy'])
        for robot in ('beta', 'gamma'):
            self.assertEqual(context['robots'][robot]['runtime']['status'], 'missing')
            self.assertIsNone(context['robots'][robot]['enabled'])
            self.assertIsNone(context['robots'][robot]['busy'])

    def test_wrong_session_and_invalid_live_data_are_explicit_and_legacy_fallback_works(self):
        self.report(dict(alpha='ACTIVE'))
        for overrides, status in ((dict(session_id='another-session'), 'session_mismatch'),
                                  (dict(stamp_ns='invalid'), 'invalid'),
                                  (dict(observed_wall_unix_s=True), 'invalid')):
            with self.subTest(overrides=overrides):
                self.live_report(dict(alpha=self.live_robot()), **overrides)
                context = engine.fleet_context(self.run, self.settings, now=self.now)
                self.assertEqual(context['sources']['rescue-fleet-status.json']['status'], status)
                self.assertIsNone(context['robots']['alpha']['enabled'])
                self.assertTrue(context['robots']['alpha']['busy'])
                self.assertEqual(context['robots']['alpha']['assignment']['source'], 'events.jsonl')
        self.live_report(dict(alpha=self.live_robot(enabled='true')))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertEqual(context['robots']['alpha']['runtime']['status'], 'invalid')
        self.assertIsNone(context['robots']['alpha']['enabled'])
        self.assertIsNone(context['robots']['alpha']['busy'])

    def test_stale_and_future_evidence_cannot_imply_free_or_healthy(self):
        self.report(dict(alpha='READY'), age=60)
        self.write('submission-robots.json', dict(robots=dict(alpha=dict(
            pose_status='available', x=1., y=2., yaw=0.))))
        os.utime(self.run/'submission-robots.json', (self.now-60, self.now-60))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertIsNone(context['robots']['alpha']['busy'])
        self.assertEqual(context['robots']['alpha']['pose']['status'], 'stale_file')
        self.assertNotIn('x', context['robots']['alpha']['pose'])
        self.assertEqual(context['sources']['events.jsonl']['status'], 'stale_report')
        self.report(dict(alpha='READY'), age=-60)
        self.assertIsNone(engine.fleet_context(self.run, self.settings, now=self.now)['robots']['alpha']['busy'])

    def test_invalid_oversized_and_partial_sources_do_not_block_planning(self):
        (self.run/'enabled-robots.json').write_text('x'*(engine.CONTEXT_FILE_BYTES+1))
        (self.run/'submission-robots.json').write_text('{"robots":NaN}')
        self.report(dict(alpha='CHECKING'))
        with (self.run/'events.jsonl').open('a') as output:
            output.write('\n{"time":')  # Concurrent append in progress.
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertEqual(context['sources']['enabled-robots.json']['status'], 'too_large')
        self.assertEqual(context['sources']['submission-robots.json']['status'], 'invalid')
        self.assertTrue(context['robots']['alpha']['busy'])
        self.write('enabled-robots.json', {})
        self.write('submission-robots.json', [])
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertTrue(all(context['sources'][p]['status'] == 'invalid'
                            for p in ('enabled-robots.json', 'submission-robots.json')))

    def test_log_tail_and_latest_complete_fleet_report_replace_old_members(self):
        self.report(dict(alpha='ACTIVE'), age=1)
        old = (self.run/'events.jsonl').read_text()
        self.report(dict(beta='READY'))
        latest = (self.run/'events.jsonl').read_text()
        (self.run/'events.jsonl').write_text('x'*engine.CONTEXT_FILE_BYTES+'\n'+old+'\n'+latest)
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertIsNone(context['robots']['alpha']['busy'])
        self.assertEqual(context['robots']['alpha']['assignment']['status'], 'missing')
        self.assertFalse(context['robots']['beta']['busy'])

    def test_malformed_pose_cannot_be_reported_as_available(self):
        self.write('submission-robots.json', dict(robots=dict(
            alpha=dict(pose_status='available', x=True, y=2., yaw=0.),
            beta=dict(pose_status='available', x=10**400, y=2., yaw=0.),
            gamma=dict(pose_status='available', x=1., y=2.))))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        for row in context['robots'].values():
            self.assertEqual(row['pose']['status'], 'invalid')
            self.assertNotIn('x', row['pose'])
        (self.run/'submission-robots.json').write_text('{"robots":{},"ros_s":1e999}')
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertEqual(context['sources']['submission-robots.json']['status'], 'invalid')

    def test_symlink_outside_session_is_not_read(self):
        outside = self.run.parent/(self.run.name+'-outside.json')
        outside.write_text('["alpha"]')
        self.addCleanup(outside.unlink)
        try:
            (self.run/'enabled-robots.json').symlink_to(outside)
        except OSError:
            self.skipTest('Symlink creation unavailable')
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertEqual(context['sources']['enabled-robots.json']['status'], 'outside_session')
        self.assertIsNone(context['robots']['alpha']['enabled'])

    def test_fleet_context_is_refreshed_each_call_and_size_is_bounded(self):
        self.report(dict(alpha='ACTIVE'))
        self.assertTrue(engine.fleet_context(self.run, self.settings, now=self.now)['robots']['alpha']['busy'])
        self.report(dict(alpha='READY'))
        self.assertFalse(engine.fleet_context(self.run, self.settings, now=self.now)['robots']['alpha']['busy'])
        self.settings['fleet']['localization_robots'] = ['robot'+str(i) for i in range(200)]
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        self.assertLessEqual(len(engine.context_json(context).encode('utf-8')), engine.FLEET_CONTEXT_BYTES)
        self.assertTrue(context['truncated'])
        self.assertEqual(len(context['robots'])+context['omitted_robot_count'], 200)
        oversized = engine.context_json(dict(robots=dict(alpha=dict(state='车'*10000))))
        self.assertLessEqual(len(oversized.encode('utf-8')), engine.FLEET_CONTEXT_BYTES)
        self.assertTrue(json.loads(oversized)['truncated'])

    def test_request_context_backward_compatibility_and_existing_rescue_schema(self):
        plan = dict(tasks=[dict(target_id=1, rescue_type='cooperative', requires_success=[])])
        event = dict(choices=[dict(delta=dict(content=json.dumps(plan)), finish_reason='stop')])
        def infer(context_kwargs):
            response = io.BytesIO(('data: '+json.dumps(event)+'\n').encode())
            opener = SimpleNamespace(open=lambda *args, **kwargs: response)
            record = {}
            with patch.object(engine.urllib.request, 'build_opener', return_value=opener):
                result = engine.resolve_plan('http://unused.invalid', 'Rescue cooperatively',
                    [dict(id=1, type='single')], {}, robot_names=['alpha', 'beta', 'gamma'],
                    record=record, **context_kwargs)
            self.assertEqual(result, plan)
            return record['request']
        old_request = infer({})
        self.assertEqual(json.loads(old_request['messages'][0]['content'].split('Robot status and task results:\n')[1]), {'robots': {}})
        self.report(dict(alpha='ACTIVE'))
        context = engine.fleet_context(self.run, self.settings, now=self.now)
        request = infer(dict(context=context))
        prompt = request['messages'][0]['content']
        supplied = json.loads(prompt.split('Robot status and task results:\n')[1])
        self.assertEqual(supplied, engine.allocation_context(context))
        self.assertEqual(set(supplied), {'robots'})
        self.assertEqual(set(supplied['robots']['alpha']), {'enabled', 'position', 'current_task'})
        self.assertNotIn('navigation-authority', prompt)
        self.assertNotIn('SLAM', prompt)
        self.assertIn('default rescue type', prompt)
        schema = request['response_format']['schema']['properties']
        self.assertEqual(schema['tasks']['items']['oneOf'][0]['properties']['rescue_type']['enum'], ['single', 'cooperative'])
        self.assertIn('enable_robots', schema)

    def test_submit_round_collects_context_before_each_inference(self):
        folder = self.run/'task2b-round-1'
        folder.mkdir()
        self.write('enabled-robots.json', ['gamma'])
        captured = []
        def resolve(*args, **kwargs):
            captured.append(kwargs['context'])
            self.write('enabled-robots.json', ['alpha'])
            return dict(tasks=[])
        with patch('builtins.input', side_effect=['first', 'n', 'second', 'n', '']), \
                patch.object(engine, 'resolve_plan', side_effect=resolve), \
                patch.object(engine, 'validate_plan', return_value=[]), \
                contextlib.redirect_stdout(io.StringIO()):
            engine.submit_round(folder, self.run, 'http://unused.invalid', self.settings, [])
        self.assertEqual(len(captured), 2)
        self.assertTrue(captured[0]['robots']['gamma']['activation_recorded'])
        self.assertIsNone(captured[1]['robots']['gamma']['activation_recorded'])
        self.assertTrue(captured[1]['robots']['alpha']['activation_recorded'])
        self.assertIsNone(captured[1]['robots']['alpha']['enabled'])
        self.assertFalse((folder/'task2b-submitted.json').exists())


class RemoteConsoleTest(unittest.TestCase):
    def test_stop_robot_submits_cancellation_even_when_effective_plan_is_empty(self):
        (self.run/'task2b-active-plan.json').write_text(json.dumps(dict(tasks=[dict(
            id='target_1',target_id=1,kind='single',operation='rescue',robots=[],
            required_robots=['alpha'],requires_success=[])],states={'target_1':'running'})))
        self.plan=dict(action='cancel_robot',cancel_robots=['alpha'],tasks=[])
        request=self.infer('Stop alpha')
        self.assertEqual(self.done(request)['status'],'ready')
        self.command('confirm',request)
        self.assertEqual(json.loads((self.round/'task2b-submitted.json').read_text()),[])
        delta=json.loads((self.round/'task2b-update.json').read_text())
        self.assertEqual(delta['cancel_robots'],['alpha'])
        self.assertEqual(delta['cancel_targets'],[1])

    def test_empty_command_does_not_submit_or_restart_worker(self):
        self.plan=dict(tasks=[])
        request=self.infer('No changes')
        self.assertEqual(self.done(request)['status'],'ready')
        self.assertTrue(self.command('confirm',request)['no_op'])
        self.assertFalse((self.round/'task2b-submitted.json').exists())

    def test_submission_begin_end_and_authenticated_zip_download(self):
        begun = self.client.call(dict(operation='submission_begin', stage=1))
        self.assertEqual(begun['stage'], 1)
        sealed = self.client.call(dict(operation='submission_end', stage=1, reason='Official cutoff'))
        self.assertTrue(sealed['sealed'])
        request = Request(self.url+'/submission?session=session-A&stage=1',
                          headers={'Authorization': 'Bearer test-token'})
        with urlopen(request) as response:
            self.assertEqual(response.headers['Content-Type'], 'application/zip')
            import zipfile
            with zipfile.ZipFile(io.BytesIO(response.read())) as archive:
                self.assertIn('robots.csv', archive.namelist())
                self.assertIn('manifest.json', archive.namelist())
        with self.assertRaises(HTTPError) as error:
            urlopen(self.url+'/submission?session=session-A&stage=1')
        self.assertEqual(error.exception.code, 401)

    def test_stage_command_uses_fixed_ros_client_without_task2b_gate(self):
        (self.run/'task2b-ready').unlink()
        with patch('log_service.subprocess.run') as run:
            run.return_value = SimpleNamespace(returncode=0, stdout='{"accepted":true}')
            result = self.client.call(dict(operation='start_stage', stage='task2b'))
            self.assertTrue(result['accepted'])
            self.assertEqual(run.call_args.args[0][-3:], ['task2b', '--session', 'session-A'])
            self.assertNotIn('shell', run.call_args.kwargs)

    def test_stage_command_rejects_bad_stage_and_ended_session(self):
        with patch('log_service.subprocess.run') as run:
            with self.assertRaises(Exception):
                self.client.call(dict(operation='start_stage', stage='arbitrary'))
            (self.run/'mission-result.json').write_text('{}')
            with self.assertRaises(Exception):
                self.client.call(dict(operation='start_stage', stage='rescue'))
            run.assert_not_called()

    def test_stage_status_reports_coordinator_error(self):
        with patch('log_service.subprocess.run') as run:
            run.return_value = SimpleNamespace(returncode=1, stdout='{"error":"another session"}')
            with self.assertRaises(Exception):
                self.client.call(dict(operation='stage_status'))

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name).resolve()
        self.run = self.root / 'session-A'
        self.run.mkdir()
        self.round = self.run / 'task2b-round-1'
        self.round.mkdir()
        (self.run / 'task2b-ready').touch()
        self.settings = dict(directory='/old/local/session', required_targets=[dict(id=1, type='single')],
                             cooperative=True, fleet=dict(localization_robots=['alpha', 'beta', 'gamma'], task_robots=dict(single_rescue=['alpha','beta','gamma'], cooperative_rescue=['alpha','beta','gamma'])))
        (self.run / 'mission-runtime.json').write_text(json.dumps(self.settings))
        (self.run / 'cooperative-targets.json').write_text(json.dumps(dict(targets=[dict(id=1, type='single', x=1., y=2.)])))
        self.plan = dict(tasks=[dict(target_id=1, robots=['gamma'], requires_success=[])])
        self.release, self.started, self.chunked = threading.Event(), threading.Event(), threading.Event()
        self.release.set()
        self.calls = []
        self.mock = patch.object(engine, 'resolve_plan', side_effect=self.resolve).start()
        self.addCleanup(patch.stopall)
        self.commands = Commands(self.root, console=engine)
        self.service = server(self.root, 'test-token', '127.0.0.1', 0, commands=self.commands)
        self.thread = threading.Thread(target=self.service.serve_forever, daemon=True)
        self.thread.start()
        self.url = f'http://127.0.0.1:{self.service.server_port}'
        self.client = Client(self.url, 'test-token', 'session-A')
        self.addCleanup(self.close)

    def close(self):
        self.release.set()
        self.service.shutdown()
        self.service.server_close()
        self.thread.join()
        deadline = time.monotonic() + 3
        while any(r['status'] == 'running' for r in self.commands.requests.values()) and time.monotonic() < deadline:
            time.sleep(.01)

    def resolve(self, url, instruction, targets, names, **kwargs):
        self.calls.append((url, instruction, kwargs['robot_names'], list(kwargs['turns'])))
        self.started.set()
        kwargs['on_chunk']('reasoning_content', 'thinking\n')
        self.chunked.set()
        if not self.release.wait(3):
            raise ValueError('Test worker timed out')
        content = json.dumps(self.plan)
        kwargs['record'].update(content=[content], reasoning_content=['thinking\n'], request={'messages': []})
        kwargs['on_chunk']('content', content)
        return self.plan

    def infer(self, text='Rescue target 1 with gamma'):
        return self.client.call(dict(operation='infer', instruction=text))['request_id']

    def done(self, request_id):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            item = self.client.call(request_id=request_id)
            if item['status'] != 'running':
                return item
            time.sleep(.01)
        self.fail('Worker did not finish')

    def command(self, operation, request_id):
        return self.client.call(dict(operation=operation, request_id=request_id))

    def test_robot_activation_confirmation_is_async_and_keeps_status_responsive(self):
        self.plan = dict(enable_robots=['gamma'], tasks=[])
        request_id = self.infer('Enable gamma')
        self.assertEqual(self.done(request_id)['status'], 'ready')
        release = threading.Event(); self.addCleanup(release.set)
        def activate(*args, **kwargs):
            release.wait(2)
            return SimpleNamespace(returncode=0, stdout='{"gamma":{"enabled":true}}')
        with patch('log_service.subprocess.run', side_effect=activate) as call:
            result = self.command('confirm', request_id)
            self.assertEqual(result['status'], 'confirming')
            self.assertEqual(self.command('confirm', request_id)['job_id'], result['job_id'])
            self.assertIn(self.client.call(request_id=request_id)['status'], ('ready','activating'))
            release.set()
            deadline=time.monotonic()+3
            while time.monotonic()<deadline:
                job=self.client.call(dict(operation='runtime_status',job_id=result['job_id']))
                if job['status'] != 'running': break
                time.sleep(.01)
            self.assertEqual(job['status'],'succeeded')
            self.assertEqual(call.call_count,1)
        self.assertFalse((self.round/'task2b-submitted.json').exists())
        self.assertEqual(json.loads((self.run/'enabled-robots.json').read_text()),['gamma'])

    def test_disable_command_updates_ledger_without_replacing_plan(self):
        self.plan=dict(disable_robots=['gamma'],tasks=[])
        (self.run/'enabled-robots.json').write_text(json.dumps(['gamma']))
        request_id=self.infer('Put gamma in standby');self.done(request_id)
        with patch('log_service.subprocess.run',return_value=SimpleNamespace(
                returncode=0,stdout='{"gamma":{"enabled":false}}')) as call:
            result=self.command('confirm',request_id)
            deadline=time.monotonic()+3
            while time.monotonic()<deadline:
                job=self.client.call(dict(operation='runtime_status',job_id=result['job_id']))
                if job['status']!='running':break
                time.sleep(.01)
            self.assertEqual(job['status'],'succeeded')
            self.assertIn('--disable',call.call_args.args[0])
        self.assertFalse((self.round/'task2b-submitted.json').exists())
        self.assertEqual(json.loads((self.run/'enabled-robots.json').read_text()),[])

    def test_stream_validation_confirmation_idempotence_and_history(self):
        self.release.clear()
        request_id = self.infer()
        self.assertTrue(self.chunked.wait(2))
        streamed = self.client.call(request_id=request_id)
        self.assertEqual(streamed['status'], 'running')
        self.assertEqual(streamed['events'][0]['text'], 'thinking\n')
        self.assertFalse((self.round / 'task2b-submitted.json').exists())
        with self.assertRaisesRegex(ValueError, '409'):
            self.command('confirm', request_id)
        with self.assertRaisesRegex(ValueError, '409'):
            self.infer('competing request')
        self.release.set()
        item = self.done(request_id)
        self.assertEqual(item['status'], 'ready')
        self.assertEqual(item['tasks'][0]['robots'], ['gamma'])
        delta = self.client.call(request_id=request_id, offset=streamed['offset'])
        self.assertEqual([e['kind'] for e in delta['events']], ['content'])
        self.assertFalse((self.round / 'task2b-submitted.json').exists())
        audit = json.loads((self.round / 'inference.jsonl').read_text())
        self.assertEqual(audit['request_id'], request_id)
        self.assertEqual(audit['content'], json.dumps(self.plan))
        self.command('confirm', request_id)
        before = (self.round / 'task2b-submitted.json').stat().st_mtime_ns
        self.command('confirm', request_id)
        self.assertEqual(before, (self.round / 'task2b-submitted.json').stat().st_mtime_ns)
        self.assertEqual(json.loads((self.round / 'task2b-submitted.json').read_text()), item['tasks'])
        self.assertIn('Rescue target 1 with gamma', self.client.call()['instructions'])
        next_id = self.infer('next instruction')
        self.assertEqual(self.done(next_id)['round'], 'task2b-round-2')
        self.assertEqual(self.calls[-1][3][0][2]['status'], 'dispatched')

    def test_invalid_robot_and_map_resource_never_submit(self):
        self.plan['tasks'][0]['robots'] = ['unknown']
        item = self.done(self.infer())
        self.assertEqual(item['status'], 'failed')
        self.assertIn('Unknown robot', item['error'])
        self.plan['tasks'][0]['robots'] = ['gamma']
        (self.run / 'cooperative-targets.json').write_text('{"targets":[]}')
        item = self.done(self.infer())
        self.assertEqual(item['status'], 'failed')
        self.assertIn('not been localized', item['error'])
        self.assertFalse((self.round / 'task2b-submitted.json').exists())

    def test_revalidate_on_confirm_and_mission_end(self):
        request_id = self.infer()
        self.assertEqual(self.done(request_id)['status'], 'ready')
        (self.run / 'cooperative-targets.json').write_text('{"targets":[]}')
        with self.assertRaisesRegex(ValueError, 'not been localized'):
            self.command('confirm', request_id)
        (self.run / 'mission-result.json').write_text('{}')
        for body in (dict(operation='confirm', request_id=request_id), dict(operation='finish'),
                     dict(operation='infer', instruction='late')):
            with self.assertRaisesRegex(ValueError, '409'):
                self.client.call(body)
        self.assertFalse((self.round / 'task2b-submitted.json').exists())

    def test_cancel_finish_and_reject_after_finish(self):
        request_id = self.infer()
        self.done(request_id)
        with self.assertRaisesRegex(ValueError, '409'):
            self.client.call(dict(operation='finish'))
        self.command('cancel', request_id)
        with self.assertRaisesRegex(ValueError, '409'):
            self.command('confirm', request_id)
        self.client.call(dict(operation='finish'))
        self.assertTrue((self.round / 'finish').is_file())
        with self.assertRaisesRegex(ValueError, '409'):
            self.infer()

    def test_finish_after_submission_uses_next_round(self):
        request_id = self.infer()
        self.done(request_id)
        self.command('confirm', request_id)
        self.client.call(dict(operation='finish'))
        self.assertTrue((self.run / 'task2b-round-2/finish').is_file())
        self.assertFalse((self.round / 'finish').exists())

    def test_restart_recovers_ready_request_and_previous_input(self):
        request_id = self.infer('previous input')
        self.done(request_id)
        restored = Commands(self.root, console=engine)
        self.assertEqual(restored.poll('session-A')['pending'], request_id)
        self.assertEqual(restored.poll('session-A')['instructions'], ['previous input'])
        with self.assertRaises(Conflict):
            restored.dispatch(dict(session='session-A', operation='infer', instruction='race'))
        restored.dispatch(dict(session='session-A', operation='confirm', request_id=request_id))
        self.assertTrue((self.round / 'task2b-submitted.json').exists())

    def test_interrupted_worker_does_not_become_confirmable(self):
        request_id = 'a' * 32
        item = dict(request_id=request_id, round=self.round.name, status='running',
                    instruction='interrupted', events=[], created=0)
        self.commands.save(self.run, item)
        restored = Commands(self.root, console=engine)
        self.assertEqual(restored.poll('session-A', request_id)['status'], 'failed')
        with self.assertRaises(Conflict):
            restored.dispatch(dict(session='session-A', operation='confirm', request_id=request_id))

    def test_auth_body_limits_and_no_arbitrary_operations(self):
        for method in ('GET', 'POST'):
            req = Request(self.url + '/commands', data=b'{}' if method == 'POST' else None)
            with self.assertRaises(HTTPError) as caught:
                urlopen(req)
            self.assertEqual(caught.exception.code, 401)
        for body in (dict(operation='shell', instruction='id'), dict(operation='infer', instruction='ok', path='/tmp/write'),
                     dict(operation='infer', instruction='x' * 16001), dict(operation='infer', instruction='\ud800')):
            with self.assertRaisesRegex(ValueError, '400'):
                self.client.call(body)
        req = Request(self.url + '/commands', data=b' ' * (128 * 1024 + 1),
                      headers={'Authorization': 'Bearer test-token'})
        with self.assertRaises(HTTPError) as caught:
            urlopen(req)
        self.assertEqual(caught.exception.code, 400)
        self.assertEqual(self.calls, [])

    def test_session_boundary_request_scope_and_symlinks(self):
        for name in ('../session-A', '/tmp', 'a/b', 'a\\b', '..', ''):
            with self.assertRaises(ValueError):
                Client(self.url, 'test-token', name).call(dict(operation='finish'))
        request_id = self.infer()
        self.done(request_id)
        other = self.root / 'session-B'
        other.mkdir()
        with self.assertRaises(ValueError):
            Client(self.url, 'test-token', other.name).call(request_id=request_id)
        with self.assertRaises(ValueError):
            self.client.call(request_id='../outside')
        try:
            (self.root / 'alias').symlink_to(self.run, target_is_directory=True)
        except OSError:
            self.skipTest('Symlink creation unavailable on this host')
        with self.assertRaises(ValueError):
            self.commands.session('alias')
        (self.round / 'task2b-instruction.txt').symlink_to(self.root / 'outside.txt')
        with self.assertRaises(ValueError):
            self.command('confirm', request_id)
        self.assertFalse((self.root / 'outside.txt').exists())

    def test_http_client_only_workflow_resume_cancel_and_finish(self):
        request_id = self.infer('original')
        self.done(request_id)
        with patch('sys.stdin.isatty', return_value=False), patch('builtins.input', side_effect=['n', ':quit']), contextlib.redirect_stdout(io.StringIO()):
            main(self.client)
        self.assertEqual(len(self.calls), 1)
        self.assertTrue((self.round / 'finish').exists())
        self.assertEqual(self.client.call(request_id=request_id)['status'], 'cancelled')

    def test_sse_callback_and_terminal_controls(self):
        events = []
        content = json.dumps(self.plan)
        rows = [dict(choices=[dict(delta={'reasoning_content': 'think'})]),
                dict(choices=[dict(delta={'content': content}, finish_reason='stop')])]
        response = [('data: ' + json.dumps(row) + '\n').encode() for row in rows]
        result = engine.read_stream(response, False, {}, lambda kind, text: events.append((kind, text)))
        self.assertEqual(result, self.plan)
        self.assertEqual(events, [('reasoning_content', 'think'), ('content', content)])
        self.assertNotIn('\x1b', safe_text('\x1b[2J'))

    def test_simultaneous_generation_rejected_and_confirmation_idempotent(self):
        self.release.clear()
        def infer(_):
            try:
                return self.infer()
            except ValueError as error:
                return str(error)
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(infer, range(4)))
        accepted = [r for r in results if not r.startswith('HTTP')]
        self.assertEqual(len(accepted), 1)
        self.assertEqual(sum(r.startswith('HTTP 409') for r in results), 3)
        self.release.set()
        self.done(accepted[0])
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(lambda _: self.command('confirm', accepted[0]), range(4)))
        self.assertTrue(all(r['status'] == 'confirmed' for r in results))
        self.assertEqual(len(self.calls), 1)

    def test_mission_ends_during_inference_is_audited_and_rejected(self):
        self.release.clear()
        request_id = self.infer()
        self.assertTrue(self.started.wait(2))
        (self.run / 'mission-result.json').write_text('{}')
        self.release.set()
        self.assertEqual(self.done(request_id)['status'], 'failed')
        self.assertIn('not accepting', json.loads((self.round / 'inference.jsonl').read_text())['error'])
        self.assertFalse((self.round / 'task2b-submitted.json').exists())

    def test_submission_recovery_after_status_save_interruption(self):
        request_id = self.infer()
        self.done(request_id)
        self.command('confirm', request_id)
        path = self.commands.request_path(self.run, self.commands.requests[('session-A', request_id)])
        saved = json.loads(path.read_text())
        saved['status'] = 'ready'  # Simulate crash after commit marker, before status save.
        path.write_text(json.dumps(saved))
        before = (self.round / 'task2b-submitted.json').stat().st_mtime_ns
        restored = Commands(self.root, console=engine)
        result = restored.dispatch(dict(operation='confirm', session='session-A', request_id=request_id))
        self.assertEqual(result['status'], 'confirmed')
        self.assertEqual(before, (self.round / 'task2b-submitted.json').stat().st_mtime_ns)

    def test_terminal_history_cursor_delete_home_end_and_digits(self):
        from prompt_toolkit.application import create_app_session
        from prompt_toolkit.input import create_pipe_input
        from prompt_toolkit.output import DummyOutput
        with create_pipe_input() as pipe, create_app_session(input=pipe, output=DummyOutput()), \
                patch('sys.stdin.isatty', return_value=True):
            editor = Editor(['old', '机器人4救援目标6'])
            pipe.send_text('\x1b[A\x1b[H1\x1b[F2\x7f3\x1b[D\x1b[3~4\r')
            self.assertEqual(editor.read('> '), '1机器人4救援目标64')
            pipe.send_text('12345\x1b[D\x1b[D\x08\x1b[3~67\r')
            self.assertEqual(editor.read('> '), '12675')
            pipe.send_text('机器人٤救援目标٦\r')
            self.assertEqual(editor.read('> '), '机器人4救援目标6')
            pipe.send_text('\x1b[A\x1b[B新指令3\r')
            self.assertEqual(editor.read('> '), '新指令3')

    def test_native_edit_bindings_delete_one_character_and_move_to_boundaries(self):
        from prompt_toolkit.application import create_app_session
        from prompt_toolkit.input import create_pipe_input
        from prompt_toolkit.output import DummyOutput
        from prompt_toolkit.keys import Keys
        from prompt_toolkit.buffer import Buffer
        with create_pipe_input() as pipe, create_app_session(input=pipe, output=DummyOutput()), \
                patch('sys.stdin.isatty', return_value=True):
            editor = Editor([])
            # Exercise decoded native Windows key events, not ANSI text sequences.
            for session in (editor.session, editor.confirm_session):
                buffer = Buffer()
                def press(key):
                    matches = session.key_bindings.get_bindings_for_keys((key,))
                    self.assertTrue(matches)
                    matches[-1].handler(SimpleNamespace(current_buffer=buffer))
                buffer.text = '机器人123'
                buffer.cursor_position = len(buffer.text)
                press(Keys.ControlH)
                self.assertEqual(buffer.text, '机器人12')
                press(Keys.Home)
                self.assertEqual(buffer.cursor_position, 0)
                press(Keys.ControlH)
                self.assertEqual(buffer.text, '机器人12')
                press(Keys.End)
                self.assertEqual(buffer.cursor_position, len(buffer.text))
                press(Keys.ControlHome)
                press(Keys.Delete)
                self.assertEqual(buffer.text, '器人12')
                press(Keys.ControlEnd)
                self.assertEqual(buffer.cursor_position, len(buffer.text))

    def test_plan_preview_separates_cancellation_from_retained_task(self):
        item = dict(status='ready', plan=dict(tasks=[], cancel_robots=['robot4']),
                    tasks=[dict(target_id=6, kind='cooperative', required_robots=['robot2','robot3'])])
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            show_plan(item)
        shown = output.getvalue()
        self.assertEqual(shown.count('LLM generated result'), 1)
        self.assertIn('"cancel_robots": [\n    "robot4"', shown)
        self.assertIn('目标 6 · rescue · cooperative · robot2, robot3', shown)
        self.assertIn('取消机器人任务: robot4', shown)
        self.assertLess(shown.index('Retained tasks'), shown.index('Changes'))

    def test_editor_loads_server_history_and_adds_input(self):
        editor = Editor(['old'])
        with patch('sys.stdin.isatty', return_value=False), patch('builtins.input', return_value='new'):
            self.assertEqual(editor.read('> '), 'new')
        self.assertEqual(editor.history, ['old', 'new'])


if __name__ == '__main__':
    unittest.main()
