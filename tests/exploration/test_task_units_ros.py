"""Real task Action/XML/Python units against non-motion Nav2 and authority peers."""
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest
import sys
sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'src/edgeai_mission'),str(Path(__file__).resolve().parents[2]/'src/edgeai_navigation'),str(Path(__file__).resolve().parents[2]/'src/edgeai_navigation/scripts')]
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rosgraph_msgs.msg import Clock
from ament_index_python.packages import get_package_prefix
from edgeai_interfaces.action import ExecuteTask
from fake_navigation import FakeNavigation

ROOT=Path(__file__).resolve().parents[2]


class TaskUnitsROS(unittest.TestCase):
    def exercise(self,correction=False,retry=False,find_targets=False):
        rclpy.init();fake=FakeNavigation();fake.follow_goal=not correction;fake.alignment_motion=correction
        if correction:
            fake.transform.transform.rotation.z=math.sin(math.pi/4)
            fake.transform.transform.rotation.w=math.cos(math.pi/4)
        if retry:fake.errors=[208,0]
        clock=fake.create_publisher(Clock,'/clock',10)
        fake.create_timer(.02,lambda:clock.publish(Clock(clock=fake.get_clock().now().to_msg())))
        executor=MultiThreadedExecutor(num_threads=4);executor.add_node(fake)
        thread=threading.Thread(target=executor.spin);thread.start();process=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary)
                settings=yaml.safe_load((ROOT/'src/edgeai_mission/config/single_rescue.yaml').read_text())
                # prepare_mission merges the arena's rescue rules (radius, offset, tolerance) at runtime.
                settings.update(yaml.safe_load((ROOT/'config/arenas/targets.yaml').read_text())['rescue_rules']['single'])
                settings.update(goal_source='map_pose',target_id=1,map_pose=[1.4 if retry else 1.,2.,0.],
                    dwell_s=.2,alignment_enabled=correction,heading_required=correction,execution_timeout_s=25.,approach_selection=dict(enabled=False))
                if find_targets:
                    settings.update(goal_source='detected_target',search_enabled=True,search_max_positions=3,search_timeout_s=15.,search_frustum=dict(enabled=False))
                    fake.search_target_id=2;fake.search_target_type='cooperative';fake.search_discover_at=1
                    fake.retained_search_targets=[dict(id=1,type='single',x=1.,y=2.,yaw=0.,spread_m=.01)]
                    fake.search_file=d/'targets.json'
                    fake.search_file.write_text(json.dumps(dict(frame_id='map',targets=fake.retained_search_targets)))
                    from std_msgs.msg import String
                    from rclpy.qos import QoSProfile,DurabilityPolicy
                    registry_pub=fake.create_publisher(String,'/targets/estimates',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                    from sensor_msgs.msg import CameraInfo
                    info=CameraInfo();info.header.frame_id='robot1/base_footprint';info.width=640;info.height=480;info.k=[500.,0.,320.,0.,500.,240.,0.,0.,1.]
                    camera_pub=fake.create_publisher(CameraInfo,'/robot1/camera/camera_info',10)
                    fake.create_timer(.05,lambda:camera_pub.publish(info))
                    fake.create_timer(.05,lambda:registry_pub.publish(String(data=fake.search_file.read_text())) if fake.search_file.exists() else None)
                (d/'rescue-config.yaml').write_text(yaml.safe_dump(settings))
                task='find_targets' if find_targets else 'single_rescue'
                if not find_targets:
                    # Fleet rescue waits for the R1 stage manager to report live
                    # membership and enables each robot's runtime before acquiring it.
                    from std_msgs.msg import String
                    from std_srvs.srv import SetBool
                    from rclpy.qos import QoSProfile,DurabilityPolicy
                    stages=fake.create_publisher(String,'/mission/stages/state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                    membership=json.dumps(dict(session_id=d.name,robots=dict(robot1=dict(enabled=True,available=True,phase='ACTIVE'))))
                    fake.create_timer(.2,lambda:stages.publish(String(data=membership)))
                    def enable(request,response):
                        response.success=True;return response
                    fake.create_service(SetBool,'/robot1/runtime/set_enabled',enable)
                # The executor requires the clock choice and unit timeout that prepare_mission always writes.
                c=dict(required_targets=[dict(id=1,type='single'),dict(id=2,type='cooperative')],directory=str(d),project_root=str(ROOT),execution_timeout_s=30.,use_sim_time=True,
                    unit_response_timeout_s=float(settings['unit_response_timeout_s']),
                    unit_worker_script=str(ROOT/'src/edgeai_mission/scripts/task_units.py'),
                    task_trees={task:str(ROOT/'src/edgeai_mission/config/tasks'/('find_targets.xml' if find_targets else 'fleet_rescue.xml'))})
                from edgeai_runtime.mission_fleet import fleet_layout
                from edgeai_nav.fleet_config import namespaced_config
                from navigation_config import load_navigation
                c['fleet']=fleet_layout(False,(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (False) or (False) else dict(robot1=[0.,0.,0.])),(list(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (False) or (False) else dict(robot1=[0.,0.,0.]))[:2 if False else 1]))
                nav=namespaced_config(load_navigation(ROOT/'src/edgeai_navigation/config','rpp'),'robot1')
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(nav))
                config=d/'config.json';config.write_text(json.dumps(c))
                binary=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/task_executor'
                with (d/'task.log').open('w+') as log:
                    process=subprocess.Popen([str(binary),'--ros-args','-p','config:='+str(config),'-p','task_name:='+task],stdout=log,stderr=log)
                    client=ActionClient(fake,ExecuteTask,'/mission/tasks/'+task+'/execute')
                    self.assertTrue(client.wait_for_server(timeout_sec=8.))
                    sent=client.send_goal_async(ExecuteTask.Goal(task_id='test-single_rescue',target_ids=[] if find_targets else [1]))
                    def wait(future):
                        end=time.monotonic()+30.
                        while not future.done() and time.monotonic()<end:time.sleep(.02)
                        self.assertTrue(future.done(),'Action timed out');return future.result()
                    handle=wait(sent);self.assertTrue(handle.accepted)
                    terminal=wait(handle.get_result_async());log.flush();log.seek(0)
                    evidence=log.read()+'\n'+(d/('target-search.log' if find_targets else 'rescue.log')).read_text()
                    evidence+='\n'+((d/'task-unit-events.jsonl').read_text()[-2400:] if (d/'task-unit-events.jsonl').exists() else 'backend did not start')
                    self.assertEqual(terminal.status,4,evidence+'\n'+terminal.result.reason)
                    result=json.loads(terminal.result.result_json)
                    self.assertTrue(result['success'],evidence)
                    self.assertTrue(result['task_result']['success'])
                    if find_targets:
                        self.assertTrue((d/'target-search-result.json').exists())
                        self.assertFalse((d/'rescue-result.json').exists())
                        self.assertEqual(len(result['task_result']['required_targets']),2)
                        self.assertEqual(len(fake.calls),1)
                        return
                    self.assertTrue((d/'rescue-result.json').exists())
                    self.assertEqual(len(fake.calls),2 if retry else 1)
                    if correction:self.assertTrue(fake.spin_calls)
        finally:
            if process and process.poll() is None:process.terminate();process.wait(timeout=20.)
            executor.shutdown();thread.join(timeout=5.);fake.destroy_node();rclpy.shutdown()

    def test_first_task_searches_missing_cooperative_target_before_rescue(self):self.exercise(find_targets=True)

    def test_real_service_adapter_can_wait_for_authority_and_dwell(self):self.exercise()
    def test_real_tree_corrects_heading_after_navigation(self):self.exercise(correction=True)
    def test_real_tree_retries_only_after_navigation_failure(self):self.exercise(retry=True)


if __name__=='__main__':
    if os.environ.get('ROS_DOMAIN_ID','0') in ('0','86'):raise SystemExit('Use an isolated test domain')
    unittest.main()
