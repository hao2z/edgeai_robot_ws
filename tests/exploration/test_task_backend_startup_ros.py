"""Exercise the executor startup boundary with a real delayed ROS backend."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_prefix
from edgeai_interfaces.action import ExecuteTask

WORKER = '''
import json, signal, sys, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
c=json.loads(Path(sys.argv[sys.argv.index('--config')+1]).read_text())
d=Path(c['directory']); counter=d/'attempts'
attempt=int(counter.read_text())+1 if counter.exists() else 1
counter.write_text(str(attempt))
if c.get('fail_first') and attempt==1: raise SystemExit(1)
signal.signal(signal.SIGTERM,lambda *_:sys.exit(0))
time.sleep(c['delay'])
rclpy.init(); n=Node('startup_test_backend')
stopping=[False]
signal.signal(signal.SIGTERM,lambda *_:stopping.__setitem__(0,True))
def ready(req,res): res.success=True;return res
def acquire(req,res):
    (d/'dispatched').write_text('yes')
    res.success=True;res.message='{"complete":true}';return res
services=[n.create_service(Trigger,'/mission/tasks/explore/ready',ready),
          n.create_service(Trigger,'/mission/tasks/explore/units/acquire',acquire)]
while not stopping[0]:rclpy.spin_once(n,timeout_sec=.02)
(d/'task-explore-worker-result.json').write_text(json.dumps(dict(success=True,cleanup_ok=True)))
n.destroy_node();rclpy.shutdown()
'''


class BackendStartupROS(unittest.TestCase):
    def exercise(self, *, fail_first=False, timeout=False, cancel=False):
        rclpy.init()
        node=rclpy.create_node('startup_test_client')
        process=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary)
                (d/'worker.py').write_text(WORKER)
                (d/'tree.xml').write_text('<root BTCPP_format="4"><BehaviorTree ID="Test"><TaskUnit operation="acquire"/></BehaviorTree></root>')
                c=dict(directory=str(d),use_sim_time=False,execution_timeout_s=30.,
                       unit_worker_script=str(d/'worker.py'),task_trees=dict(explore=str(d/'tree.xml')),
                       delay=5. if timeout or cancel else .5,fail_first=fail_first,
                       stage_management=dict(task_backend_startup_timeout_s=.3 if timeout else 5.,
                                             task_backend_startup_attempts=2 if fail_first else 1))
                (d/'config.json').write_text(json.dumps(c))
                binary=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/task_executor'
                with (d/'executor.log').open('w+') as log:
                    process=subprocess.Popen([str(binary),'--ros-args','-p','config:='+str(d/'config.json'),
                                              '-p','task_name:=explore'],stdout=log,stderr=log)
                    client=ActionClient(node,ExecuteTask,'/mission/tasks/explore/execute')
                    self.assertTrue(client.wait_for_server(timeout_sec=5.))
                    def wait(future):
                        rclpy.spin_until_future_complete(node,future,timeout_sec=12.)
                        self.assertTrue(future.done());return future.result()
                    goal=wait(client.send_goal_async(ExecuteTask.Goal(task_id='startup')))
                    self.assertTrue(goal.accepted)
                    if cancel:
                        deadline=time.monotonic()+3.
                        while not (d/'attempts').exists() and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.02)
                        wait(goal.cancel_goal_async())
                    result=wait(goal.get_result_async())
                    log.flush();log.seek(0);evidence=log.read()
                    self.assertEqual(result.status,5 if cancel else 6 if timeout else 4,evidence)
                    self.assertEqual((d/'dispatched').exists(),not (timeout or cancel),evidence)
                    if not timeout:self.assertEqual(int((d/'attempts').read_text()),2 if fail_first else 1)
                    if timeout:self.assertIn('readiness timed out',result.result.reason)
                    if not (timeout or cancel):self.assertIn('TASK_BACKEND_READY',evidence)
                    client.destroy()
        finally:
            if process and process.poll() is None:process.terminate();process.wait(timeout=20.)
            node.destroy_node();rclpy.shutdown()

    def test_delayed_ready_retries_before_any_operation(self):self.exercise(fail_first=True)
    def test_startup_timeout_never_dispatches(self):self.exercise(timeout=True)
    def test_cancel_during_startup_never_dispatches(self):self.exercise(cancel=True)
