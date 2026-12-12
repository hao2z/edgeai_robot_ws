"""Exercise actual Windows file sharing and concurrent SSH key persistence."""
import base64
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from scripts.deployment import robot_hardware as hardware


@unittest.skipUnless(sys.platform == 'win32', 'Windows host-side key persistence')
class HostKeysTest(unittest.TestCase):
    def setUp(self):
        import paramiko
        self.key = paramiko.RSAKey.generate(1024)

    def result(self, host='test-host'):
        return {'_keys': [(host, self.key.get_name(), self.key.asbytes())]}

    def test_repeated_keys_do_not_rewrite_the_file(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(hardware, 'ROOT', Path(directory)):
            hardware.remember_host_keys(self.result())
            known = Path(directory) / 'runtime/robot-tools/known_hosts'
            os.utime(known, ns=(1_000_000_000, 1_000_000_000))
            before = known.stat().st_mtime_ns
            hardware.remember_host_keys(self.result())
            self.assertEqual(known.stat().st_mtime_ns, before)

    def test_transient_windows_rename_denial_is_retried(self):
        original = Path.replace
        calls = []

        def replace(path, destination):
            calls.append(path)
            if len(calls) == 1:
                raise PermissionError('simulated Windows reader')
            return original(path, destination)

        with tempfile.TemporaryDirectory() as directory, patch.object(hardware, 'ROOT', Path(directory)), \
                patch.object(Path, 'replace', replace), patch.object(hardware.time, 'sleep'):
            hardware.remember_host_keys(self.result())
            self.assertEqual(len(calls), 2)
            self.assertTrue((Path(directory) / 'runtime/robot-tools/known_hosts').is_file())

    def test_parallel_processes_keep_both_hosts(self):
        code = '''import base64,sys
from pathlib import Path
from scripts.deployment import robot_hardware as h
h.ROOT=Path(sys.argv[1])
h.remember_host_keys({'_keys': [(sys.argv[2], 'ssh-rsa', base64.b64decode(sys.argv[3]))]})
'''
        with tempfile.TemporaryDirectory() as directory:
            value = base64.b64encode(self.key.asbytes()).decode()
            children = [subprocess.Popen([sys.executable, '-c', code, directory, host, value],
                                         cwd=hardware.ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                        for host in ('first-host', 'second-host')]
            for child in children:
                _, error = child.communicate(timeout=30)
                self.assertEqual(child.returncode, 0, error.decode(errors='replace'))
            import paramiko
            known = paramiko.HostKeys(str(Path(directory) / 'runtime/robot-tools/known_hosts'))
            self.assertEqual(set(known), {'first-host', 'second-host'})


if __name__ == '__main__':
    unittest.main()
