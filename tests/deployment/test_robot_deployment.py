"""Source packaging checks; never connects to a robot."""
import json
from pathlib import Path
import tarfile
import tempfile
import os
import shutil
import subprocess
import sys
import unittest
from unittest.mock import patch

from scripts.deployment import deploy_robots
from scripts.deployment.source_sync import sync_archive


class RobotDeploymentTest(unittest.TestCase):
    @unittest.skipIf(sys.platform == 'win32', 'Remote build bootstrap executes in Linux bash')
    def test_build_bootstraps_project_without_modifying_student_environment(self):
        for existing_student in (True, False):
            with self.subTest(existing_student=existing_student), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                home = root / 'home'
                project = root / 'edgeai/project'
                scripts = project / 'scripts/deployment'
                scripts.mkdir(parents=True)
                shutil.copyfile(deploy_robots.ROOT / 'scripts/deployment/build-robot.sh', scripts / 'build-robot.sh')
                # Allow dependency preparation, then stop at the first Pixi
                # activation; no network, package install or ROS build occurs.
                (scripts / 'dependency_network.py').write_text(
                    "import json,os,pathlib\npathlib.Path(os.environ['TRACE']).write_text("
                    "json.dumps({'cuda':os.environ.get('CONDA_OVERRIDE_CUDA')}))\n")
                binary = home / '.pixi/bin'
                binary.mkdir(parents=True)
                for name, body in [('pixi', 'exit 73'), ('id', 'echo happy-wheels')]:
                    path = binary / name
                    path.write_text('#!/bin/bash\n' + body + '\n')
                    path.chmod(0o755)
                template = home / 'student_ws' if existing_student else \
                    project / 'docs/competition/Robot testing materias updated/locks/happy-wheels'
                template.mkdir(parents=True)
                (template / 'pixi.toml').write_text('verified robot manifest\n')
                (template / 'pixi.lock').write_text('verified robot lock\n')
                trace = root / 'trace.json'
                result = subprocess.run(['bash', str(scripts / 'build-robot.sh')],
                                        env=dict(os.environ, HOME=str(home), TRACE=str(trace),
                                                 CONDA_OVERRIDE_CUDA='12.4'), capture_output=True, text=True)
                self.assertEqual(result.returncode, 73, result.stderr)
                environment = project.parent / 'environment'
                for name in ('pixi.toml', 'pixi.lock'):
                    self.assertEqual((environment / name).read_bytes(), (template / name).read_bytes())
                self.assertIsNone(json.loads(trace.read_text())['cuda'])
                self.assertEqual((home / 'student_ws').exists(), existing_student)

    def test_archive_has_repeatable_hash_and_preserves_uncommitted_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'src/example').mkdir(parents=True)
            source = root / 'src/example/node.py'
            source.write_text('print("current working tree")\n')
            files = b'src/example/node.py\0src/deleted.py\0'
            with patch.object(deploy_robots, 'ROOT', root), \
                    patch.object(deploy_robots.subprocess, 'check_output', return_value=files):
                first = deploy_robots.archive_sources(root / 'first.tar.gz')
                second = deploy_robots.archive_sources(root / 'second.tar.gz')
            self.assertEqual(first, second)
            with tarfile.open(root / 'first.tar.gz') as archive:
                self.assertEqual(archive.getnames(), ['src/example/node.py'])
                self.assertEqual(archive.extractfile('src/example/node.py').read(), source.read_bytes())

    def test_hardware_digest_ignores_mission_config_but_tracks_driver_sources(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            files = {'src/edgeai_hardware/config/wheel_velocity.yaml': 'max_linear_m_s: 0.15\n',
                     'config/arenas/real_test.yaml': 'min_known_area_m2: 5.0\n',
                     'pixi.lock': 'lock\n'}

            def digests(changes):
                for name, text in {**files, **changes}.items():
                    (root / name).parent.mkdir(parents=True, exist_ok=True)
                    (root / name).write_text(text)
                listing = b'\0'.join(name.encode() for name in files) + b'\0'
                with patch.object(deploy_robots, 'ROOT', root), \
                        patch.object(deploy_robots.subprocess, 'check_output', return_value=listing):
                    full = deploy_robots.archive_sources(root / 'source.tar.gz')
                return full, deploy_robots.hardware_digest(root / 'source.tar.gz')

            full, hardware = digests({})
            arena_full, arena_hardware = digests({'config/arenas/real_test.yaml': 'min_known_area_m2: 20.0\n'})
            self.assertNotEqual(full, arena_full)
            self.assertEqual(hardware, arena_hardware)
            _, driver_hardware = digests({'src/edgeai_hardware/config/wheel_velocity.yaml': 'max_linear_m_s: 0.2\n'})
            self.assertNotEqual(hardware, driver_hardware)

    def test_numbering_matches_hardware_interfaces(self):
        import yaml
        root = deploy_robots.ROOT
        hosts = json.loads((root / 'config/robot_hosts.json').read_text())
        interfaces = yaml.safe_load((root / 'src/edgeai_hardware/config/hardware_interfaces.yaml').read_text())
        for namespace, host in hosts.items():
            profile = interfaces['robots'][host['name']]
            self.assertEqual(profile['namespace'], namespace)
            self.assertEqual(profile['domain_id'], host['domain'])

    def test_sync_preserves_unchanged_files_and_rebuilds_changed_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            project = root / 'deployed'
            (root / 'src').mkdir()
            source = root / 'src/node.cpp'
            source.write_text('old content')
            with patch.object(deploy_robots, 'ROOT', root), \
                    patch.object(deploy_robots.subprocess, 'check_output', return_value=b'src/node.cpp\0'):
                deploy_robots.archive_sources(root / 'source.tar.gz')
                sync_archive(root / 'source.tar.gz', project)
                deployed = project / 'src/node.cpp'
                os.utime(deployed, (1, 1))
                sync_archive(root / 'source.tar.gz', project)
                self.assertEqual(deployed.stat().st_mtime, 1)
                source.write_text('new content')
                deploy_robots.archive_sources(root / 'source.tar.gz')
                sync_archive(root / 'source.tar.gz', project)
                self.assertEqual(deployed.read_text(), 'new content')
                self.assertGreater(deployed.stat().st_mtime, 1)


if __name__ == '__main__':
    unittest.main()
