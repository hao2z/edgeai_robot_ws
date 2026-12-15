"""One robot activation failure must not discard other robots' readiness."""
import json
from pathlib import Path
import sys
import threading
import tempfile
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/edgeai_mission/scripts'))
from stage_manager import StageManager


class FleetActivationTests(unittest.TestCase):
    def test_confirmed_membership_needs_no_new_service_request(self):
        import time
        from edgeai_runtime.robot_runtime_client import RobotRuntimeClient
        from unittest.mock import Mock
        client=RobotRuntimeClient.__new__(RobotRuntimeClient)
        client.config=dict(fleet=dict(robots=['robot1']),deployment=dict(status_timeout_s=5.))
        client.node=Mock()
        client.rows={'robot1':(time.monotonic(),dict(enabled=True,phase='ACTIVE',
            activation_confirmed=True,error=''))}
        client.set_enabled('robot1',True)
        client.node.create_client.assert_not_called()

    def test_lost_service_reply_completes_from_new_confirmed_state(self):
        import time
        from edgeai_runtime.robot_runtime_client import RobotRuntimeClient
        from unittest.mock import Mock, patch
        client=RobotRuntimeClient.__new__(RobotRuntimeClient)
        client.config=dict(fleet=dict(robots=['robot1']),stage_management=dict(robot_activation_timeout_s=1.))
        client.node=Mock();client.group=None;client.rows={}
        service=client.node.create_client.return_value
        service.wait_for_service.return_value=True
        future=service.call_async.return_value;future.done.return_value=False
        def publish(_):
            client.rows['robot1']=(time.monotonic(),dict(enabled=True,activation_confirmed=True,error=''))
        with patch('edgeai_runtime.robot_runtime_client.time.sleep',side_effect=publish):
            client.set_enabled('robot1',True)
        service.call_async.assert_called_once()
        future.cancel.assert_called_once()
        client.node.destroy_client.assert_called_once_with(service)

    def test_remote_stage_owner_receives_map_but_task_worker_remains_read_only(self):
        import rclpy
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        rclpy.init()
        try:
            with tempfile.TemporaryDirectory() as temporary:
                path=Path(temporary)
                (path/'mission-runtime.json').write_text(json.dumps(dict(remote_execution=True)))
                for owns in (False,True):
                    node=LocalizationRuntime(path,dict(backend='slam',localization_namespaces=['robot3'],
                        manages_localization=owns),node_name='role_test_'+str(owns).lower())
                    try:
                        topics={subscription.topic_name for subscription in node.initialization_subscriptions}
                        self.assertEqual('/map' in topics, owns)
                        self.assertTrue(node.remote_execution)
                        self.assertEqual(node.manages_localization, owns)
                    finally:node.destroy_node()
        finally:rclpy.shutdown()

    def test_localizing_standby_robot_samples_before_shared_ready(self):
        from edgeai_runtime.robot_runtime import RobotRuntime
        sys.path.insert(0, str(ROOT/'src/edgeai_runtime/scripts'))
        from robot_agent import RobotAgent
        sampled = []
        agent = SimpleNamespace(robot='robot3', profiles={'localization':None},
                                profile_lock=threading.Lock(), local_navigation=False,
                                telemetry=SimpleNamespace(set_active=lambda robots:sampled.append(robots)))
        agent.required_sensor_robots = lambda:RobotAgent.required_sensor_robots(agent)
        manager = RobotRuntime.__new__(RobotRuntime)
        manager.node=agent
        manager.runtime=SimpleNamespace(localization_state=lambda:dict(ready=False))
        manager.active=set()
        manager.transitions={};manager.errors={};manager.localized=False
        manager.applied_enabled={}
        manager.owned_robots=('robot3',);manager.fleet={'robots':{'robot3':{}}}
        state=manager.snapshot()
        self.assertFalse(state['robot3']['enabled'])
        self.assertEqual(sampled[-1], {'robot3'})
        agent.profiles.clear()
        manager.snapshot()
        self.assertEqual(sampled[-1], set())

    def test_partial_activation_keeps_healthy_robots(self):
        names = ['robot1', 'robot2', 'robot3']
        requested = []
        def enable(robot, enabled):
            requested.append((robot, enabled))
            if robot == 'robot1':
                raise RuntimeError('Agent disconnected')
        owner = SimpleNamespace(
            config=dict(fleet=dict(search_robots=names, localization_robots=names)),
            runtime=SimpleNamespace(localization_state=lambda:dict(ready=True)),
            robots=SimpleNamespace(snapshot=lambda:{r:dict(available=True) for r in names},set_enabled=enable),
            reference=None, shutting_down=threading.Event(), reservation=threading.Lock(), publish=lambda:None)
        owner.reservation.acquire()
        outcome = []
        goal = SimpleNamespace(request=SimpleNamespace(operation='activate_search'), is_cancel_requested=False,
                               succeed=lambda:outcome.append('success'), abort=lambda:outcome.append('failure'))
        result = StageManager.execute(owner, goal)
        self.assertTrue(result.success, result.reason)
        self.assertEqual(outcome, ['success'])
        self.assertEqual(json.loads(result.details_json)['active_robots'], ['robot2','robot3'])
        self.assertIn('robot1', json.loads(result.details_json)['unavailable_robots'])
        self.assertFalse(owner.reservation.locked())
        self.assertCountEqual(requested, [(r,True) for r in names])

    def test_overlapping_enable_requests_wait_and_apply_once(self):
        import time
        import rclpy
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from std_srvs.srv import SetBool
        from edgeai_runtime.robot_runtime import RobotRuntime
        rclpy.init()
        node=rclpy.create_node('runtime_enable_overlap_test')
        node.reservation=threading.Lock();node.telemetry=None;node.publish=lambda:None
        config=dict(fleet=dict(robots={'test_robot':{}},mapping_robots=[],search_robots=[],
                              localization_robots=['test_robot']))
        runtime=SimpleNamespace(localization_state=lambda:dict(ready=True,active_robots=[],verified_robots=[]))
        manager=RobotRuntime(node,config,runtime,ReentrantCallbackGroup())
        applied=[]
        def apply(robot,enabled):
            applied.append(enabled)
            time.sleep(.25)
            if enabled:manager.active.add(robot)
            else:manager.active.discard(robot)
        manager._set_enabled=apply
        executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
        thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
        clients=[node.create_client(SetBool,'/test_robot/runtime/set_enabled') for _ in range(2)]
        try:
            self.assertTrue(all(c.wait_for_service(timeout_sec=3.) for c in clients))
            futures=[c.call_async(SetBool.Request(data=True)) for c in clients]
            deadline=time.monotonic()+5.
            while not all(f.done() for f in futures) and time.monotonic()<deadline:time.sleep(.01)
            self.assertTrue(all(f.done() for f in futures))
            self.assertTrue(all(f.result().success for f in futures))
            self.assertEqual(applied,[True])
            self.assertTrue(manager.snapshot()['test_robot']['activation_confirmed'])
        finally:
            executor.shutdown();thread.join(timeout=3.)
            node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
