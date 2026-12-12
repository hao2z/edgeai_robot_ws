"""Physical session boundaries; no network or robot motion."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from scripts.deployment.robot_services import mission


class RobotServicesTest(unittest.TestCase):
    def load(self, clock=False, domains=None):
        value = dict(use_sim_time=clock, directory='/tmp/physical-session', project_root='/source',
            fleet=dict(robots={'robot1': {}, 'robot2': {}}, mapping_robots=['robot1'],
                       search_robots=['robot1'], localization_robots=['robot1', 'robot2']),
            deployment=dict(r1_endpoint='tcp/130.237.11.123:18988', robot_domains=domains or {}))
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'mission.json'
            path.write_text(json.dumps(value))
            return mission(path)

    def test_rejects_simulation_or_unspecified_time(self):
        for clock in (True, None):
            with self.assertRaisesRegex(ValueError, 'use_sim_time'):
                self.load(clock)

    def test_preserves_session_and_assigns_separate_domains(self):
        value, session = self.load()
        self.assertEqual(session, 'physical-session')
        self.assertEqual(value['deployment']['robot_domains'], {'robot1': 86, 'robot2': 88})

    def test_rejects_duplicate_domains(self):
        with self.assertRaisesRegex(ValueError, 'distinct'):
            self.load(domains={'robot1': 86, 'robot2': 86})

    def test_physical_manifest_inherits_deployed_domains_without_target_truth(self):
        from scripts.deployment.robot_services import ROOT
        from scripts.deployment.physical_config import load
        config = load(ROOT/'config/arenas/real_test.yaml', ROOT)
        session = config['directory'].split('/')[-1]
        self.assertEqual(session, 'physical-fleet')
        self.assertEqual(config['deployment']['robot_domains']['robot4'], 92)
        self.assertEqual(config['fleet']['robots']['robot2']['initial_relative_pose'], [0., .6, 0.])
        self.assertEqual(config['rescue_rules']['single']['dwell_s'], 10.)
        self.assertFalse(config['use_sim_time'])
        self.assertFalse(config['mapping']['initial_pose_perturbation']['enabled'])
        self.assertTrue(all('pose' not in t for t in config['required_targets']))

    @unittest.skipIf(sys.platform == 'win32', 'Linux process ownership')
    def test_absent_status_and_stop_never_signal_other_processes(self):
        from scripts.deployment import robot_services_remote as service
        with tempfile.TemporaryDirectory() as temporary, patch.object(service, 'ROOT', Path(temporary)), \
                patch.object(service.os, 'killpg') as kill:
            self.assertEqual(service.main(dict(action='status'))['processes'], {})
            self.assertEqual(service.main(dict(action='stop'))['operation'], 'stopped')
            kill.assert_not_called()
