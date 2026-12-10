"""Local truth replay stays separate from authoritative edge rescue results."""
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/remote'))
from local_audit import audit_session
from session_client import SessionMirror


class LocalAuditTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.local = Path(self.temp.name)/'local'
        self.mirror = Path(self.temp.name)/'edge'
        self.local.mkdir()
        self.mirror.mkdir()
        self.config = dict(goal_source='detected_target', target_radius_m=.5,
                           yaw_tolerance_rad=.25, dwell_s=2., radius_m=.7,
                           stopped_linear_mps=.02, stopped_angular_rps=.05)
        self.configure()

    def configure(self):
        for name in ('rescue-config.yaml', 'cooperative-rescue-config.yaml'):
            (self.local/name).write_text(yaml.safe_dump(self.config))

    def record(self, cooperative=False):
        name = 'cooperative-target-2.json' if cooperative else 'rescue-target-1.json'
        task = 'cooperative_rescue' if cooperative else 'single_rescue'
        robots = ['robot1', 'robot2'] if cooperative else ['robot2']
        record = dict(success=True, target_id=2 if cooperative else 1,
            goal=dict(approach_distance_m=.35, approach_angle_rad=0.),
            success_evidence=dict(task=task, target_id=2 if cooperative else 1,
                target_pose=[0., 0., 0.], sample_time_s=3.5,
                robots=[dict(robot=r, pose=[.4, 0., math.pi], distance_m=.4,
                             yaw_error_rad=0., truth=dict(available=False)) for r in robots]))
        path = self.mirror/name
        path.write_text(json.dumps(record))
        return path

    def truth(self, robot='robot2', end=4, x=.4, yaw=math.pi):
        path = self.local/('truth.jsonl' if robot == 'robot1' else robot+'-truth.jsonl')
        path.write_text('\n'.join(json.dumps(dict(status='ok', sample_time=float(i),
            robot_world=[x, 0., yaw], targets_world=[dict(id=t, pose=[0., 0., 0.])
                                                    for t in (1, 2)])) for i in range(end+1)))
        return path

    def run_audit(self, now=10.):
        return audit_session(self.local, results_directory=self.mirror, now=now)

    def saved(self, name='rescue-target-1'):
        return json.loads((self.local/(name+'-local-audit.json')).read_text(encoding='utf-8'))

    def test_robot2_replay_keeps_source_and_truth_unchanged(self):
        source = self.record()
        truth = self.truth()
        original = {p:p.read_bytes() for p in (source, truth)}
        self.assertEqual(self.run_audit()[0]['status'], 'passed')
        result = self.saved()
        self.assertTrue(result['local_only'])
        self.assertEqual(result['success_evidence']['robots'][0]['robot'], 'robot2')
        for path, data in original.items():
            self.assertEqual(path.read_bytes(), data)
        self.assertEqual(sorted(p.name for p in self.mirror.iterdir()), [source.name])

    def test_finished_record_deduplicated_even_when_truth_grows(self):
        self.record()
        self.truth()
        self.run_audit()
        paths = list(self.local.glob('*-local-audit.*'))
        before = {p:(p.stat().st_mtime_ns, p.read_bytes()) for p in paths}
        self.truth(end=5)
        self.assertEqual(self.run_audit(now=20.), [])
        self.assertEqual(before, {p:(p.stat().st_mtime_ns, p.read_bytes()) for p in paths})

    def test_missing_truth_and_lagging_tail_retry_without_wait(self):
        self.record()
        self.assertEqual(self.run_audit()[0]['status'], 'pending')
        self.assertEqual(self.run_audit(now=12.), [])
        self.truth(end=3)
        self.assertEqual(self.run_audit(now=11.), [])  # rate limit, no sleep
        self.assertEqual(self.run_audit(now=12.)[0]['status'], 'pending')
        self.truth(end=4)
        self.assertEqual(self.run_audit(now=14.)[0]['status'], 'passed')
        log = (self.local/'rescue-target-1-local-audit.log').read_text(encoding='utf-8')
        self.assertEqual(log.count('LOCAL_AUDIT'), 2)

    def test_incomplete_tail_failure_is_not_finalized(self):
        self.record()
        self.truth(end=3, x=.8)
        self.assertEqual(self.run_audit()[0]['status'], 'pending')
        self.assertTrue(self.saved()['retryable'])
        self.truth(end=4, x=.8)
        self.assertEqual(self.run_audit(now=12.)[0]['status'], 'failed')
        self.assertFalse(self.saved()['retryable'])

    def test_cooperative_requires_both_robots_and_uses_cooperative_radius(self):
        self.record(cooperative=True)
        self.truth(robot='robot1', x=.6)
        self.truth(robot='robot2', x=.6)
        self.assertEqual(self.run_audit()[0]['status'], 'passed')
        result = self.saved('cooperative-target-2')
        self.assertEqual(result['parameters']['radius'], .7)
        self.assertEqual(len(result['success_evidence']['robots']), 2)
        self.config['radius_m'] = .5
        self.configure()
        self.assertEqual(self.run_audit(now=11.)[0]['status'], 'failed')

    def test_effective_heading_override_and_configured_speed_limit(self):
        source = self.record()
        record = json.loads(source.read_text())
        record['success_evidence']['heading_required'] = False
        source.write_text(json.dumps(record))
        self.truth(yaw=0.)
        self.assertEqual(self.run_audit()[0]['status'], 'passed')
        self.config['stopped_linear_mps'] = .001
        self.configure()
        path = self.local/'robot2-truth.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        rows[2]['robot_world'][0] = .405
        path.write_text('\n'.join(json.dumps(row) for row in rows))
        self.assertEqual(self.run_audit(now=12.)[0]['status'], 'failed')

    def test_partial_failed_and_invalid_evidence_do_not_break_other_records(self):
        path = self.record()
        path.write_text('{"success":')
        self.assertEqual(self.run_audit(), [])
        path.write_text(json.dumps(dict(success=False)))
        self.assertEqual(self.run_audit(), [])
        path.write_text(json.dumps(dict(success=True, target_id=1)))
        self.assertEqual(self.run_audit()[0]['status'], 'unavailable')
        self.record()
        self.truth()
        self.assertEqual(self.run_audit(now=11.)[0]['status'], 'passed')

    def test_legacy_parking_offset_matches_existing_judge(self):
        self.config.pop('target_radius_m')
        self.config.update(position_tolerance_m=.1, normal_offset_m=.35)
        self.configure()
        self.record()
        self.truth(x=.4)
        self.assertEqual(self.run_audit()[0]['status'], 'passed')
        truth = self.saved()['success_evidence']['robots'][0]['truth']
        self.assertEqual(truth['position_reference'], 'parking_point')
        self.assertAlmostEqual(truth['distance_m'], .05)

    def test_missing_or_malformed_config_can_be_repaired_later(self):
        self.record()
        self.truth()
        config = self.local/'rescue-config.yaml'
        config.unlink()
        self.assertEqual(self.run_audit()[0]['status'], 'unavailable')
        config.write_text('radius_m: [')
        self.assertEqual(self.run_audit(now=11.)[0]['status'], 'unavailable')
        self.configure()
        self.assertEqual(self.run_audit(now=12.)[0]['status'], 'passed')


    def test_session_mirror_retries_late_truth_and_preserves_local_inputs(self):
        record = self.record().read_bytes()
        truth = self.truth(end=3)
        initial_truth = truth.read_bytes()
        mirror = SessionMirror(self.local, 'http://unused', 'test-token')
        clock = 10.

        def receive(url, token, destination, *, session):
            source = destination/session
            source.mkdir(parents=True, exist_ok=True)
            (source/'rescue-target-1.json').write_bytes(record)
            (source/truth.name).write_text('remote truth must stay in the mirror')
            (source/'rescue-target-1-local-audit.json').write_text('{}')
            (source/'mission.log').write_text(f'tick {clock}')

        with patch('session_client.sync_once', side_effect=receive), \
                patch('session_client.time.monotonic', side_effect=lambda: clock), \
                patch('local_audit.audit_session', wraps=audit_session) as audit:
            mirror.sync()
            self.assertEqual(self.saved()['status'], 'pending')
            self.assertEqual(truth.read_bytes(), initial_truth)
            self.assertEqual((self.local/'rescue-target-1.json').read_bytes(), record)

            self.truth(end=4)
            clock = 11.
            mirror.sync()
            self.assertEqual((self.local/'mission.log').read_text(), 'tick 11.0')
            self.assertEqual(self.saved()['status'], 'pending')
            self.assertEqual(audit.call_count, 1)

            # The last successful mirror pass should consume late truth even
            # if the periodic scan is not due before the session exits.
            mirror.sync(final=True)
            self.assertEqual(self.saved()['status'], 'passed')
            self.assertEqual(audit.call_count, 2)
            self.assertEqual((mirror.source/'rescue-target-1.json').read_bytes(), record)
            self.assertEqual((self.local/'rescue-target-1.json').read_bytes(), record)

    def test_session_mirror_audit_errors_leave_publication_running(self):
        mirror = SessionMirror(self.local, 'http://unused', 'test-token')
        mirror.source.mkdir(parents=True)
        log = mirror.source/'mission.log'
        log.write_text('first\n')
        messages = io.StringIO()
        with patch('session_client.sync_once'), \
                patch('session_client.time.monotonic', return_value=10.) as clock, \
                patch('local_audit.audit_session', side_effect=RuntimeError('audit failure')) as audit, \
                redirect_stdout(messages):
            mirror.sync()
            log.write_text('first\nsecond\n')
            clock.return_value = 15.
            mirror.sync()
        self.assertEqual(audit.call_count, 2)
        self.assertEqual((self.local/'mission.log').read_text(), 'first\nsecond\n')
        self.assertEqual(messages.getvalue().count('R1 local truth audit failed'), 1)

    def test_standalone_task_result_is_audited_but_fleet_summary_is_skipped(self):
        self.record(cooperative=True).rename(self.mirror/'cooperative-result.json')
        (self.mirror/'rescue-result.json').write_text(json.dumps(dict(success=True, completed_target_ids=[1])))
        self.truth(robot='robot1')
        self.truth(robot='robot2')
        self.assertEqual([update['record'] for update in self.run_audit()], ['cooperative-result.json'])
        self.assertEqual(self.saved('cooperative-result')['status'], 'passed')


if __name__ == '__main__':
    unittest.main()
