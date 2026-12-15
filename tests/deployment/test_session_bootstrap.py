"""Coordinator resources are provisioned explicitly, without a robot or shared paths."""
import json
from pathlib import Path
import sys
import tempfile
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/remote'), str(ROOT/'src/edgeai_runtime')]
from session_bootstrap import stage, load


class SessionBootstrapTests(unittest.TestCase):
    def test_r1_finds_source_launch_resources_without_robot_package_install(self):
        with tempfile.TemporaryDirectory() as temporary:
            script='''import sys
from pathlib import Path
sys.path.insert(0,str(Path(sys.argv[1])/'scripts/remote'))
from coordinator_resources import register
register(sys.argv[1],sys.argv[2])
from ament_index_python.packages import get_package_share_directory
for package in ('edgeai_navigation','edgeai_mapping','edgeai_exploration'):
 assert Path(get_package_share_directory(package)).resolve()==Path(sys.argv[1])/'src'/package
'''
            subprocess.run([sys.executable,'-c',script,str(ROOT),temporary],check=True)

    def test_different_root_and_no_robot_process_are_sufficient(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            source, target = base/'monitor/run1', base/'r1/run1'
            source.mkdir(parents=True)
            config = dict(directory=str(source), project_root=ROOT.as_posix(),
                          map_basename=str(source/'map'), use_sim_time=False,
                          fleet=dict(robots={'robot1': {}, 'robot2': {}}))
            (source/'mission-runtime.json').write_text(json.dumps(config))
            (source/'nav2-runtime.yaml').write_text('tree: '+ROOT.as_posix()+'/src/tree.xml\n')
            (source/'robot1-frontier-runtime.yaml').write_text('/**:\n  ros__parameters:\n    frontier_heading_angles: [0, 1.57]\n')
            stage(config, target)
            # Original monitor files are unavailable after transfer.
            (source/'mission-runtime.json').unlink()
            (source/'nav2-runtime.yaml').unlink()
            path = load(target, base/'r1/project')
            installed = json.loads(path.read_text())
            self.assertEqual(installed['directory'], str(target))
            self.assertEqual(installed['project_root'], str(base/'r1/project'))
            self.assertFalse(installed['use_sim_time'])
            self.assertTrue((target/'nav2-runtime.yaml').is_file())
            self.assertTrue((target/'robot1-frontier-runtime.yaml').is_file())
            import yaml
            self.assertEqual(Path(yaml.safe_load((target/'nav2-runtime.yaml').read_text())['tree']),
                             base/'r1/project/src/tree.xml')

    def test_missing_provisioning_fails_immediately_instead_of_waiting_for_robot(self):
        with tempfile.TemporaryDirectory() as temporary:
            with self.assertRaisesRegex(RuntimeError, 'stage prepared resources'):
                load(Path(temporary), ROOT)


if __name__ == '__main__':
    unittest.main()
