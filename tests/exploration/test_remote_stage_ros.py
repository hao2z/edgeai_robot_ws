"""Exercise edge orchestration against the real local stage Action owner."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from edgeai_interfaces.action import ManageStage

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/remote'), str(ROOT/'src/edgeai_mission')]
from stage_proxy import StageProxy
from edgeai_runtime.runtime_resources import bundle, install


class RemoteStageROS(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        self.local, self.edge = root/'local/session', root/'edge/session'
        self.local.mkdir(parents=True)
        self.edge.mkdir(parents=True)
        worker = '''import argparse,json,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--step');p.add_argument('--config');a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory'])
if a.step=='supplement_mapping':
 while True:time.sleep(.02)
if a.step=='save_map':
 (d/'map.yaml').write_text('image: map.pgm\\nresolution: 0.05\\norigin: [0, 0, 0]\\n')
 (d/'map.pgm').write_bytes(b'P5\\n1 1\\n255\\n\\xff')
(d/('stage-'+a.step+'-result.json')).write_text(json.dumps(dict(success=True,step=a.step)))
'''
        for directory in (self.local, self.edge):
            (directory/'worker.py').write_text(worker)
        config = dict(directory=str(self.local), project_root=str(ROOT),
            map_basename=str(self.local/'map'), coordinator_host='r1',
            worker_script=str(self.local/'worker.py'), post_mapping_localization=False,
            stage_management=dict(shutdown_timeout_s=.5))
        # Real fleet relay is covered separately; this fixture tests stage ownership only.
        (self.local/'mission-runtime.json').write_text(json.dumps(config))
        remote_path = install(bundle(config), self.edge, ROOT)
        self.log = (root/'stage.log').open('w+')
        self.process = subprocess.Popen(['python3', str(ROOT/'src/edgeai_mission/scripts/stage_manager.py'),
            '--config', str(self.local/'mission-runtime.json')], stdout=self.log, stderr=self.log)
        rclpy.init()
        self.proxy = StageProxy(json.loads(remote_path.read_text()), remote_path)
        self.node = rclpy.create_node('edge_stage_test')
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.proxy)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        self.client = ActionClient(self.node, ManageStage, '/mission/stages/manage')
        self.assertTrue(self.client.wait_for_server(timeout_sec=10))
        deadline = time.monotonic()+10
        while not self.proxy.client.server_is_ready() and time.monotonic()<deadline:
            time.sleep(.05)
        if not self.proxy.client.server_is_ready():
            self.log.seek(0)
            self.fail(self.log.read())

    def tearDown(self):
        self.proxy.stopping.set()
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.proxy.close()
        self.proxy.destroy_node()
        self.node.destroy_node()
        rclpy.shutdown()
        self.process.terminate()
        self.process.wait(timeout=15)
        self.log.close()
        self.temp.cleanup()

    def wait(self, future):
        deadline = time.monotonic()+15
        while not future.done() and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertTrue(future.done())
        return future.result()

    def test_save_returns_only_after_remote_map_is_installed(self):
        goal = self.wait(self.client.send_goal_async(ManageStage.Goal(operation='save_map', timeout_sec=10.)))
        self.assertTrue(goal.accepted)
        result = self.wait(goal.get_result_async()).result
        self.assertTrue(result.success, result.reason)
        self.assertEqual((self.edge/'cooperative-map.pgm').read_bytes(), (self.local/'map.pgm').read_bytes())
        self.assertTrue(json.loads((self.edge/'mission-runtime.json').read_text())['remote_execution'])

    def test_edge_worker_cancellation_releases_stage_slot(self):
        goal = self.wait(self.client.send_goal_async(ManageStage.Goal(operation='supplement_mapping', timeout_sec=10.)))
        self.assertTrue(goal.accepted)
        deadline = time.monotonic()+5
        while self.proxy.runtime.worker is None and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertIsNotNone(self.proxy.runtime.worker)
        self.wait(goal.cancel_goal_async())
        self.assertFalse(self.wait(goal.get_result_async()).result.success)
        self.assertIsNone(self.proxy.runtime.worker)
        self.assertFalse(self.proxy.reservation.locked())


if __name__ == '__main__':
    unittest.main()
