"""ROS-independent checks for restricted remote coordinator management."""
import base64
import io
import json
import os
from pathlib import Path
import sys
import tarfile
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts/remote'))
from coordinator_service import Supervisor, extract_snapshot, server, validate


def archive(name='snapshot.json', data=b'{}', kind=tarfile.REGTYPE):
    stream = io.BytesIO()
    with tarfile.open(fileobj=stream, mode='w:gz') as package:
        entry = tarfile.TarInfo(name)
        entry.type = kind
        entry.size = len(data) if kind == tarfile.REGTYPE else 0
        package.addfile(entry, io.BytesIO(data))
    return stream.getvalue()


class DeploymentTest(unittest.TestCase):
    @unittest.skipUnless(os.environ.get('EDGEAI_REMOTE_IMPORT_ROOT'), 'requires deployed Jazzy environment')
    def test_actual_task_runtime_imports(self):
        import subprocess
        root = Path(os.environ['EDGEAI_REMOTE_IMPORT_ROOT'])
        script = (root/'scripts/remote/build-coordinator.sh').read_text()
        # Exercise the exact import guard used before the build success marker.
        guard = script.split('python3 - "$root" <<\'PY\'\n', 1)[1].split('\nPY\n', 1)[0]
        result = subprocess.run([sys.executable, '-', str(root)], input=guard,
                                text=True, capture_output=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('Coordinator runtime imports OK', result.stdout)
        print(result.stdout.strip())

    def test_rejects_commands_invalid_sessions_domains(self):
        for request in [dict(operation='shell'), dict(operation='start', command='id'),
                        dict(operation='start', session='../escape'),
                        dict(operation='start', session='a;id'),
                        dict(operation='start', domain=True),
                        dict(operation='start', domain=233)]:
            with self.subTest(request=request), self.assertRaises(ValueError):
                validate(request)

    def test_archive_rejects_traversal_absolute_links(self):
        with tempfile.TemporaryDirectory() as root:
            for name, kind in [('../escape', tarfile.REGTYPE), ('/escape', tarfile.REGTYPE),
                               ('link', tarfile.SYMTYPE), ('a\\..\\escape', tarfile.REGTYPE)]:
                with self.subTest(name=name), self.assertRaises(ValueError):
                    extract_snapshot(archive(name, kind=kind), Path(root))

    def test_stage_start_requires_build_and_preserves_existing_snapshot(self):
        with tempfile.TemporaryDirectory() as root:
            supervisor = Supervisor(Path(root)/'project', Path(root)/'build', Path(root)/'runs')
            request = dict(operation='stage', session='test-3', archive=base64.b64encode(archive()).decode())
            self.assertTrue(supervisor.dispatch(request)['staged'])
            with self.assertRaises(ValueError):
                supervisor.dispatch(request)
            self.assertEqual((Path(root)/'runs/test-3/snapshot.json').read_text(), '{}')
            with self.assertRaises(ValueError):
                supervisor.dispatch(dict(operation='start', session='test-3'))
            self.assertFalse(supervisor.status()['running'])

    def test_http_auth_fixed_operations_and_status(self):
        with tempfile.TemporaryDirectory() as root:
            supervisor = Supervisor(root, root, root)
            service = server('test-token', supervisor, port=0)
            thread = threading.Thread(target=service.serve_forever, daemon=True)
            thread.start()
            url = f'http://127.0.0.1:{service.server_port}/control'
            try:
                for token, payload, expected in [('', {'operation':'status'}, 401),
                        ('test-token', {'operation':'shell'}, 400),
                        ('test-token', {'operation':'start','session':'../x'}, 400)]:
                    with self.assertRaises(HTTPError) as error:
                        urlopen(Request(url, json.dumps(payload).encode(), headers={'Authorization':'Bearer '+token}))
                    self.assertEqual(error.exception.code, expected)
                    error.exception.close()
                with urlopen(Request(url, b'{"operation":"status"}', headers={'Authorization':'Bearer test-token'})) as response:
                    self.assertFalse(json.load(response)['running'])
            finally:
                service.shutdown()
                service.server_close()
                thread.join()

    def test_log_export_excludes_credentials(self):
        with tempfile.TemporaryDirectory() as root:
            supervisor = Supervisor(root, root, root)
            directory = Path(root)/'session'
            directory.mkdir()
            (directory/'start.log').write_text('ready')
            (directory/'coordinator.key').write_text('secret')
            result = supervisor.dispatch(dict(operation='logs', session='session'))
            with tarfile.open(fileobj=io.BytesIO(base64.b64decode(result['archive']))) as package:
                self.assertEqual(package.getnames(), ['start.log'])

    @unittest.skipIf(os.name == 'nt', 'POSIX process groups are exercised on R1')
    def test_managed_build_excludes_parallel_start_and_stops_process(self):
        with tempfile.TemporaryDirectory() as root:
            project = Path(root)/'project'
            scripts = project/'scripts/remote'
            scripts.mkdir(parents=True)
            (scripts/'build-coordinator.sh').write_text('#!/bin/bash\nexec sleep 60\n')
            supervisor = Supervisor(project, Path(root)/'build', Path(root)/'runs')
            try:
                self.assertTrue(supervisor.dispatch(dict(operation='build', session='unit'))['running'])
                with self.assertRaises(ValueError):
                    supervisor.dispatch(dict(operation='start', session='other'))
                with self.assertRaises(ValueError):
                    supervisor.dispatch(dict(operation='stop', session='other'))
                time.sleep(.1)
                self.assertFalse(supervisor.dispatch(dict(operation='stop', session='unit'))['running'])
            finally:
                supervisor.stop()


if __name__ == '__main__':
    unittest.main()
