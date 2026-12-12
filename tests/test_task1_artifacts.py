import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import yaml
from edgeai_autonomy.task1_artifacts import export_handover


class HandoverTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)
        (self.path/'map.pgm').write_bytes(b'P5\n2 2\n255\n\xff\xff\x00\x80')
        (self.path/'map.yaml').write_text(yaml.safe_dump({'image': str(self.path/'map.pgm'),
            'resolution': .05, 'origin': [-1., -2., 0.]}))
        self.target = {'id': 7, 'type': 'cooperative', 'frame_id': 'map', 'position': [1.,2.,.3],
                       'normal': [0.,1.,0.], 'quaternion_xyzw': [0.,0.,0.,1.]}

    def test_portable_bundle_and_hashes(self):
        result = export_handover(self.path, [self.target], 20., 'reachable_viewpoints_exhausted')
        self.assertEqual(yaml.safe_load((self.path/'map.yaml').read_text())['image'], 'map.pgm')
        for name, digest in result['sha256'].items():
            self.assertEqual(hashlib.sha256((self.path/name).read_bytes()).hexdigest(), digest)
        self.assertEqual(json.loads((self.path/'targets.json').read_text())['targets'], [self.target])

    def test_duplicate_or_wrong_frame_cannot_publish_handover(self):
        with self.assertRaises(ValueError):
            export_handover(self.path, [self.target, self.target], 20., 'exhausted')
        self.assertFalse((self.path/'handover.json').exists())
        self.target['frame_id'] = 'odom'
        with self.assertRaises(ValueError):
            export_handover(self.path, [self.target], 20., 'exhausted')

    def test_invalid_quaternion_and_nonfinite_positions_rejected(self):
        self.target['quaternion_xyzw'] = [0.,0.,0.,0.]
        with self.assertRaises(ValueError):
            export_handover(self.path, [self.target], 20., 'exhausted')
        self.target['quaternion_xyzw'] = [0.,0.,0.,1.]
        self.target['position'][0] = float('nan')
        with self.assertRaises(ValueError):
            export_handover(self.path, [self.target], 20., 'exhausted')

    def test_empty_arena_can_export_empty_target_list(self):
        self.assertEqual(export_handover(self.path, [], 20., 'exhausted')['target_count'], 0)
