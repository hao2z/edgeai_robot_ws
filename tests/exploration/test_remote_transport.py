"""ROS-independent bridge configuration and HTTP log replication checks."""
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
from urllib.error import HTTPError
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts/remote'))
from bridge_config import REMOTE_CYCLONEDDS_URI, make_config
from log_service import log_path, read_chunk, server, sync_once
from session_client import publish_file


class RemoteTransportTest(unittest.TestCase):
    def test_disappearing_status_file_does_not_block_other_logs(self):
        with tempfile.TemporaryDirectory() as root, tempfile.TemporaryDirectory() as dest:
            vanished = Path(root)/'a-status.json'
            vanished.write_text('{}')
            (Path(root)/'mission.log').write_text('still running\n')
            service = server(root, 'test-only', '127.0.0.1', 0)
            thread = threading.Thread(target=service.serve_forever, daemon=True)
            thread.start()
            original = read_chunk
            def disappear(folder, name, *args):
                if name == vanished.name:
                    vanished.unlink()
                return original(folder, name, *args)
            try:
                with patch('log_service.read_chunk', side_effect=disappear):
                    sync_once(f'http://127.0.0.1:{service.server_port}', 'test-only', dest)
                self.assertEqual((Path(dest)/'mission.log').read_text(), 'still running\n')
                self.assertTrue((Path(dest)/'.log-cursors.json').is_file())
            finally:
                service.shutdown()
                service.server_close()
                thread.join()

    def test_remote_bridge_matches_container_localhost_discovery(self):
        domain = ET.fromstring(REMOTE_CYCLONEDDS_URI).find('Domain')
        self.assertEqual(domain.find('General/Interfaces/NetworkInterface').get('name'), 'lo')
        self.assertEqual(domain.findtext('General/AllowMulticast'), 'false')
        self.assertEqual(domain.find('Discovery/Peers/Peer').get('Address'), '127.0.0.1')
        with tempfile.TemporaryDirectory() as root:
            key = Path(root)/'bridge.key'
            key.write_text('test-only')
            routes = {'service_clients': ['/mapping/runtime/(?:snapshot|status)']}
            remote = make_config('remote', 199, 'tcp/127.0.0.1:18988', key, routes)
            self.assertEqual(remote['plugins']['ros2dds']['ros_automatic_discovery_range'], 'LOCALHOST')
            self.assertEqual(remote['plugins']['ros2dds']['allow']['service_clients'], routes['service_clients'])
            local = make_config('local', 194, 'tcp/127.0.0.1:18988', key, routes)
            self.assertNotIn('ros_automatic_discovery_range', local['plugins']['ros2dds'])

    def test_remote_logs_remain_visible_to_existing_local_follower(self):
        with tempfile.TemporaryDirectory() as root:
            source, target = Path(root)/'remote.log', Path(root)/'mission.log'
            target.touch()
            with target.open() as follower:
                source.write_text('first\n')
                publish_file(source, target)
                self.assertEqual(follower.read(), 'first\n')
                source.write_text('first\nsecond\n')
                publish_file(source, target)
                publish_file(source, target)
                self.assertEqual(follower.read(), 'second\n')
                source.write_text('rotated\n')
                publish_file(source, target)
                self.assertEqual(target.read_text(), 'rotated\n')

    def test_empty_allowlist_blocks_unlisted_interfaces_and_long_actions(self):
        with tempfile.TemporaryDirectory() as root:
            key = Path(root)/'key'
            key.write_text('test-only')
            c = make_config('local', 198, 'tcp/localhost:18988', key,
                            {'publishers': ['/edgeai_probe/.*']})
            ros = c['plugins']['ros2dds']
            self.assertEqual(ros['allow']['action_clients'], [])
            self.assertEqual(ros['queries_timeout']['actions']['get_result'], 86400.)
            self.assertFalse(c['scouting']['multicast']['enabled'])

    def test_incremental_logs_rotation_auth_and_path_boundary(self):
        with tempfile.TemporaryDirectory() as root, tempfile.TemporaryDirectory() as dest:
            log = Path(root)/'mission.log'
            log.write_text('first\n')
            service = server(root, 'test-only', '127.0.0.1', 0)
            thread = threading.Thread(target=service.serve_forever, daemon=True)
            thread.start()
            url = f'http://127.0.0.1:{service.server_port}'
            try:
                with self.assertRaises(HTTPError) as error:
                    urlopen(url+'/files')
                self.assertEqual(error.exception.code, 401)
                sync_once(url, 'test-only', dest)
                with log.open('a') as stream:
                    stream.write('second\n')
                sync_once(url, 'test-only', dest)
                sync_once(url, 'test-only', dest)
                self.assertEqual((Path(dest)/log.name).read_text(), 'first\nsecond\n')
                log.rename(Path(root)/'old.log')
                log.write_text('rotated\n')
                sync_once(url, 'test-only', dest)
                self.assertEqual((Path(dest)/log.name).read_text(), 'rotated\n')
                log.write_text('x\n')
                sync_once(url, 'test-only', dest)
                self.assertEqual((Path(dest)/log.name).read_text(), 'x\n')
                snapshot = Path(root)/'result.json'
                snapshot.write_text('{"ok":false}')
                sync_once(url, 'test-only', dest)
                snapshot.write_text('{"ok":true}')
                sync_once(url, 'test-only', dest)
                self.assertTrue(json.loads((Path(dest)/snapshot.name).read_text())['ok'])
                (Path(dest)/log.name).write_text('')
                sync_once(url, 'test-only', dest)
                self.assertEqual((Path(dest)/log.name).read_text(), 'x\n')
                with self.assertRaises(ValueError):
                    log_path(root, '../secret.txt')
                with self.assertRaises(ValueError):
                    log_path(root, 'credential.key')
            finally:
                service.shutdown()
                service.server_close()
                thread.join()


if __name__ == '__main__':
    unittest.main()
