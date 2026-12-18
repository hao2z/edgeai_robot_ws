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
        # Organizer starts, all facing +X: happy (1.2, 1.2) is 0.8 m left of mapper bashful (1.2, 0.4).
        self.assertEqual(sorted(config['fleet']['robots']), ['robot1', 'robot2', 'robot3', 'robot4'])
        self.assertEqual(config['arena_start_pose'], [1.2, 0.4, 0.0])
        prior = config['fleet']['robots']['robot4']['initial_relative_pose']
        self.assertEqual([round(v, 6) for v in prior], [0., .8, 0.])
        prior = config['fleet']['robots']['robot2']['initial_relative_pose']
        self.assertEqual([round(v, 6) for v in prior], [-.8, 0., 0.])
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

    @unittest.skipIf(sys.platform == 'win32', 'Linux process ownership')
    def test_other_session_is_replaced_only_on_request(self):
        from scripts.deployment import robot_services_remote as service
        request = dict(action='start', session='new', enable_motion=True, config_sha256='b', robot='robot3')
        with tempfile.TemporaryDirectory() as temporary, patch.object(service, 'ROOT', Path(temporary)), \
                patch.object(service, 'alive', return_value=True), patch.object(service, 'stop') as stop:
            state = Path(temporary)/'runtime/services/processes.json'
            state.parent.mkdir(parents=True)
            old = dict(session='old', enable_motion=True, config_sha256='a', processes={'agent': {'pid': 1}})
            state.write_text(json.dumps(old))
            with self.assertRaisesRegex(RuntimeError, 'stop them before restarting'):
                service.main(request)
            stop.assert_not_called()
            # Replacement stops only recorded processes, then continues the normal start checks.
            with self.assertRaisesRegex(RuntimeError, 'Required deployed file missing'):
                service.main(dict(request, replace=True))
            stop.assert_called_once_with(old['processes'])
            self.assertFalse(state.exists())

    def test_readiness_runs_probe_in_agent_environment_and_domain(self):
        from scripts.deployment import robot_services
        from scripts.deployment.app_readiness import requirements

        class Stream:
            def __init__(self, data=b''):
                self.data, self.written = data, ''
                self.channel = self
            def read(self): return self.data
            def write(self, text): self.written += text
            def shutdown_write(self): pass
            def recv_exit_status(self): return 1

        class Client:
            def exec_command(self, command, timeout):
                self.command, self.stdin = command, Stream()
                reply = {'ok': False, 'missing': ['robot3/base_footprint->robot3/lidar_link']}
                return self.stdin, Stream(b'noise\n' + json.dumps(reply).encode()), Stream()

        client = Client()
        result = robot_services.readiness(client, 'robot3', 90)
        self.assertFalse(result['ok'])
        self.assertIn('ROS_DOMAIN_ID=90', client.command)
        self.assertIn('env.sh', client.command)
        self.assertIn('ros-command.sh python3 - robot3', client.command)
        self.assertIn('def requirements', client.stdin.written)
        with self.assertRaises(ValueError):
            robot_services.readiness(client, 'robot3', 999)
        needed = {(kind, name, detail) for kind, name, detail in requirements('robot3')}
        self.assertIn(('tf', 'robot3/base_footprint', 'robot3/lidar_link'), needed)
        self.assertIn(('topic', '/robot3/scan', None), needed)
