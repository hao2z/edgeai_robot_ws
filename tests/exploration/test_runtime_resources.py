"""Cross-host handover must preserve session isolation and path ownership."""
import base64
import json
from pathlib import Path
import re
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/edgeai_mission'))
sys.path.insert(0, str(ROOT/'scripts/remote'))
from edgeai_runtime.runtime_resources import bundle, install
from mission_routes import routes


class RuntimeResourcesTest(unittest.TestCase):
    def test_named_map_and_rebased_config_survive_host_change(self):
        with tempfile.TemporaryDirectory() as workspace:
            root = Path(workspace)
            local, remote = root/'robot'/'session', root/'edge'/'session'
            local.mkdir(parents=True)
            config = dict(directory=str(local), project_root=str(root/'robot'),
                          map_basename=str(local/'map'), tree=str(local/'mission-trees/integrated.xml'))
            (local/'mission-runtime.json').write_text(json.dumps(config))
            (local/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (local/'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
            (local/'secret.key').write_text('never transfer')
            payload = bundle(config)
            self.assertNotIn('secret.key', payload['resources'])
            path = install(payload, remote, root/'edge')
            installed = json.loads(path.read_text())
            self.assertTrue(installed['remote_execution'])
            self.assertEqual(installed['tree'], str(remote/'mission-trees/integrated.xml'))
            self.assertEqual(installed['map_basename'], str(remote/'cooperative-map'))
            self.assertEqual((remote/'cooperative-map.pgm').read_bytes(), (local/'map.pgm').read_bytes())

    def test_unknown_resource_or_session_rejected_before_writes(self):
        with tempfile.TemporaryDirectory() as workspace:
            root = Path(workspace)/'session'
            payload = dict(session_id='session', source_directory='/old', source_root='/repo', resources={
                'mission-runtime.json': base64.b64encode(b'{}').decode(),
                '../credentials.key': base64.b64encode(b'x').decode()})
            with self.assertRaises(ValueError):
                install(payload, root, workspace)
            self.assertFalse((root/'mission-runtime.json').exists())
            payload.update(session_id='other', resources={})
            with self.assertRaises(ValueError):
                install(payload, root, workspace)

    def test_routes_are_directional_and_do_not_export_raw_sensors(self):
        config = dict(fleet=dict(localization_robots=['robot1', 'robot2', 'robot3']))
        local, edge = routes(config, 'local'), routes(config, 'remote')
        self.assertEqual(local['publishers'], edge['subscribers'])
        self.assertEqual(local['action_servers'], edge['action_clients'])
        def allowed(name, patterns):
            return any(re.fullmatch(pattern, name) for pattern in patterns)
        self.assertTrue(allowed('/robot3/navigation/rescue_to_pose', local['action_servers']))
        self.assertTrue(allowed('/robot3/explore/candidates', local['publishers']))
        for name in ('/tf', '/tf_static', '/robot3/scan', '/robot3/odom', '/robot3/cmd_vel', '/robot3/camera/image_raw'):
            self.assertFalse(allowed(name, local['publishers']+local['subscribers']))


if __name__ == '__main__':
    unittest.main()
