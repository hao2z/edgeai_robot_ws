"""Bridge discovery is unrestricted while authentication remains mandatory."""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts/remote'))
from bridge_config import make_config


class BridgeConfigTests(unittest.TestCase):
    def test_all_roles_discover_interfaces_without_allowlist(self):
        with tempfile.TemporaryDirectory() as temporary:
            token = Path(temporary)/'bridge.key'
            token.write_text('test-only')
            for role in ('local', 'remote'):
                config = make_config(role, 196, 'tcp/127.0.0.1:18988', token,
                                     {'publishers': ['formerly-restricted']})
                self.assertNotIn('allow', config['plugins']['ros2dds'])
                self.assertNotIn('deny', config['plugins']['ros2dds'])
                self.assertIn('usrpwd', config['transport']['auth'])


if __name__ == '__main__':
    unittest.main()
