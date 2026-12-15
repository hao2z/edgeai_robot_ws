"""Hot resource updates of a running R1 session."""
import base64
import json
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/remote'), str(ROOT/'scripts/deployment')]

import session_update  # noqa: E402
from session_update_payload import commit, compare  # noqa: E402

LOCAL_SESSION = '/mnt/d/ws/runtime/sessions/physical/s1'
LOCAL_ROOT = '/mnt/d/ws'


class ApplyOnR1(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.run = Path(self.temporary.name)/'s1'
        self.run.mkdir()
        self.runtime = dict(project_root=str(ROOT), directory=str(self.run),
                            single_rescue_assignment=dict(timeout_robot_cooldown_s=15.), fleet=dict(robots={}))
        (self.run/'mission-runtime.json').write_text(json.dumps(self.runtime))
        rescue = ROOT/'runtime/sessions/physical/physical-20261213-195348-611/rescue-config.yaml'
        self.rescue = yaml.safe_load(rescue.read_text()) if rescue.is_file() else None

    def tearDown(self):
        self.temporary.cleanup()

    def body(self, resources):
        return dict(session='s1', operation='update_resources', resources=resources,
                    source_directory=LOCAL_SESSION, source_root=LOCAL_ROOT)

    def test_rebases_paths_and_patches_only_dispatch_keys(self):
        nav = dict(bt_navigator=dict(ros__parameters=dict(
            default_nav_to_pose_bt_xml=LOCAL_ROOT+'/src/edgeai_navigation/config/behavior_trees/x.xml',
            map=LOCAL_SESSION+'/cooperative-map.yaml')))
        patch = dict(single_rescue_assignment=dict(timeout_robot_cooldown_s=5.))
        result = session_update.apply(self.run, self.body({
            'nav2-runtime.yaml': base64.b64encode(yaml.safe_dump(nav).encode()).decode(),
            'mission-runtime.json': base64.b64encode(json.dumps(patch).encode()).decode()}))
        self.assertEqual(sorted(result['updated']), ['mission-runtime.json', 'nav2-runtime.yaml'])
        self.assertTrue(result['restart_required'])
        params = yaml.safe_load((self.run/'nav2-runtime.yaml').read_text())['bt_navigator']['ros__parameters']
        self.assertEqual(params['default_nav_to_pose_bt_xml'], str(ROOT)+'/src/edgeai_navigation/config/behavior_trees/x.xml')
        self.assertEqual(params['map'], str(self.run)+'/cooperative-map.yaml')
        runtime = json.loads((self.run/'mission-runtime.json').read_text())
        self.assertEqual(runtime['single_rescue_assignment'], dict(timeout_robot_cooldown_s=5.))
        self.assertEqual(runtime['directory'], str(self.run))
        self.assertTrue((self.run/'resource-updates.jsonl').is_file())

    def test_rejects_unlisted_files_and_runtime_keys(self):
        with self.assertRaisesRegex(ValueError, 'not hot-updatable'):
            session_update.apply(self.run, self.body({'mission-trees/integrated.xml': base64.b64encode(b'<x/>').decode()}))
        with self.assertRaisesRegex(ValueError, 'accepts only'):
            session_update.apply(self.run, self.body({
                'mission-runtime.json': base64.b64encode(json.dumps(dict(fleet={})).encode()).decode()}))
        with self.assertRaisesRegex(ValueError, 'fields'):
            session_update.apply(self.run, dict(self.body({}), extra=1))

    @unittest.skipIf(not (ROOT/'runtime/sessions/physical/physical-20261213-195348-611').is_dir(), 'no recorded session')
    def test_invalid_rescue_config_is_rejected_before_writing(self):
        broken = dict(self.rescue, approach_selection=dict(self.rescue['approach_selection'], angles_deg=[120]))
        with self.assertRaises(ValueError):
            session_update.apply(self.run, self.body({
                'rescue-config.yaml': base64.b64encode(yaml.safe_dump(broken).encode()).decode()}))
        self.assertFalse((self.run/'rescue-config.yaml').exists())
        result = session_update.apply(self.run, self.body({
            'rescue-config.yaml': base64.b64encode(yaml.safe_dump(self.rescue).encode()).decode()}))
        self.assertEqual(result, dict(updated=['rescue-config.yaml'], restart_required=False))


class LocalPayload(unittest.TestCase):
    def test_compare_ignores_paths_and_commit_converges(self):
        with tempfile.TemporaryDirectory() as directory:
            generated, session = Path(directory)/'generated', Path(directory)/'session'
            generated.mkdir(); session.mkdir()
            for folder in (generated, session):
                (folder/'rescue-config.yaml').write_text(yaml.safe_dump(dict(dwell_s=10., log=str(folder)+'/x')))
                (folder/'mission-runtime.json').write_text(json.dumps(dict(directory=str(folder),
                    single_rescue_assignment=dict(a=1))))
            self.assertEqual(compare(generated, session, ROOT), ({}, {}))
            (generated/'rescue-config.yaml').write_text(yaml.safe_dump(dict(dwell_s=8., log=str(generated)+'/x')))
            (generated/'mission-runtime.json').write_text(json.dumps(dict(directory=str(generated),
                single_rescue_assignment=dict(a=2))))
            files, keys = compare(generated, session, ROOT)
            self.assertEqual(files, {'rescue-config.yaml': dict(dwell_s=8., log=str(session)+'/x')})
            self.assertEqual(keys, dict(single_rescue_assignment=dict(a=2)))
            payload = dict(resources={
                'rescue-config.yaml': base64.b64encode(yaml.safe_dump(files['rescue-config.yaml']).encode()).decode(),
                'mission-runtime.json': base64.b64encode(json.dumps(keys).encode()).decode()})
            commit(payload, session)
            self.assertEqual(compare(generated, session, ROOT), ({}, {}))


if __name__ == '__main__':
    unittest.main()
