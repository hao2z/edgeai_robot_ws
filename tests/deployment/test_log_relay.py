import sys
from pathlib import Path
import tempfile
import unittest
import ast

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_runtime'))
from edgeai_runtime.log_relay import read_logs, apply_logs, CHUNK


class LogRelayTests(unittest.TestCase):
    def test_incremental_reconnect_and_rotation(self):
        with tempfile.TemporaryDirectory() as source, tempfile.TemporaryDirectory() as dest:
            path = Path(source)/'navigation.log'
            path.write_bytes(b'a'*(CHUNK+7))
            cursors = apply_logs(dest, read_logs({'profiles': source}, {}))
            cursors.update(apply_logs(dest, read_logs({'profiles': source}, cursors)))
            self.assertEqual((Path(dest)/'profiles/navigation.log').read_bytes(), path.read_bytes())
            self.assertEqual(read_logs({'profiles': source}, cursors), {})
            path.write_bytes(b'new\n')
            apply_logs(dest, read_logs({'profiles': source}, cursors))
            self.assertEqual((Path(dest)/'profiles/navigation.log').read_bytes(), b'new\n')

    def test_reject_escape_and_ignore_credentials(self):
        with tempfile.TemporaryDirectory() as source, tempfile.TemporaryDirectory() as dest:
            (Path(source)/'bridge.key').write_text('private')
            self.assertEqual(read_logs({'services': source}, {}), {})
            with self.assertRaises(ValueError):
                apply_logs(dest, {'../../escape.log': {}})


if __name__ == '__main__':
    unittest.main()
