"""Real stage API with non-motion workers, isolated from simulation/robots."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from edgeai_interfaces.action import ManageStage
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[2]
WORKER = '''import argparse,json,time,signal
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--step');p.add_argument('--config');a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory'])
(d/'worker.pid').write_text(str(__import__('os').getpid()))
if a.step=='supplement_mapping':
 while True:time.sleep(.05)
(d/('stage-'+a.step+'-result.json')).write_text(json.dumps(dict(success=True,step=a.step)))
'''
LOCALIZATION = '''import argparse,json,time,signal
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--config');a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory'])
(d/'localizer.pid').write_text(str(__import__('os').getpid()))
(d/'localization-state.json').write_text(json.dumps(dict(ready=True,phase='READY')))
signal.signal(signal.SIGTERM,lambda *_:exit(0))
while True:time.sleep(.05)
'''


class StageManagementROS(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)
        worker = self.directory/'worker.py'
        worker.write_text(WORKER)
        localizer = self.directory/'localization.py'
        localizer.write_text(LOCALIZATION)
        config = self.directory/'config.json'
        config.write_text(json.dumps(dict(directory=str(self.directory), use_sim_time=False, worker_script=str(worker),
            post_mapping_localization=True, localization_worker_script=str(localizer),
            stage_management=dict(shutdown_timeout_s=1.))))
        self.output = (self.directory/'manager.log').open('w+')
        self.process = subprocess.Popen(['python3', str(ROOT/'src/edgeai_mission/scripts/stage_manager.py'),
            '--config', str(config)], stdout=self.output, stderr=self.output)
        rclpy.init()
        self.node = rclpy.create_node('stage_api_test')
        self.client = ActionClient(self.node, ManageStage, '/mission/stages/manage')
        if not self.client.wait_for_server(timeout_sec=15):
            self.output.seek(0)
            self.fail(self.output.read())

    def tearDown(self):
        self.process.terminate()
        self.process.wait(timeout=15)
        self.output.close()
        self.node.destroy_node()
        rclpy.shutdown()
        self.temp.cleanup()

    def wait(self, future, timeout=10):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), 'ROS stage response timeout')
        return future.result()

    def send(self, operation, timeout=0.):
        return self.wait(self.client.send_goal_async(ManageStage.Goal(operation=operation, timeout_sec=timeout)))

    def status(self):
        client = self.node.create_client(Trigger, '/mission/stages/status')
        self.assertTrue(client.wait_for_service(timeout_sec=5))
        result = self.wait(client.call_async(Trigger.Request()))
        self.node.destroy_client(client)
        return json.loads(result.message)

    def test_success_idempotent_localization_and_explicit_stop(self):
        goal = self.send('save_map')
        self.assertTrue(self.wait(goal.get_result_async()).result.success)
        goal = self.send('start_localization')
        self.assertTrue(self.wait(goal.get_result_async()).result.success)
        pid = int((self.directory/'localizer.pid').read_text())
        self.assertTrue(self.status()['localization']['ready'])
        goal = self.send('start_localization')
        self.assertTrue(self.wait(goal.get_result_async()).result.success)
        self.assertEqual(pid, int((self.directory/'localizer.pid').read_text()))
        goal = self.send('stop_localization')
        self.assertTrue(self.wait(goal.get_result_async()).result.success)
        self.assertEqual(self.status()['localization']['phase'], 'STOPPED')
        self.assertFalse(Path(f'/proc/{pid}').exists())

    def test_conflict_cancel_timeout_and_unknown_operation(self):
        self.assertFalse(self.send('execute_shell').accepted)
        goal = self.send('supplement_mapping')
        self.assertTrue(goal.accepted)
        self.assertFalse(self.send('save_map').accepted)
        result = goal.get_result_async()
        self.assertTrue(self.wait(goal.cancel_goal_async()).goals_canceling)
        self.assertEqual(self.wait(result).status, 5)
        goal = self.send('supplement_mapping', .25)
        terminal = self.wait(goal.get_result_async())
        self.assertEqual(terminal.status, 6)
        self.assertIn('timed out', terminal.result.reason)
        pid = int((self.directory/'worker.pid').read_text())
        self.assertFalse(Path(f'/proc/{pid}').exists())

    def test_shutdown_stops_retained_localization(self):
        goal = self.send('start_localization')
        self.assertTrue(self.wait(goal.get_result_async()).result.success)
        pid = int((self.directory/'localizer.pid').read_text())
        self.process.terminate()
        self.process.wait(timeout=10)
        self.assertFalse(Path(f'/proc/{pid}').exists())


if __name__ == '__main__':
    unittest.main()
