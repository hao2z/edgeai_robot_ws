"""Opt-in same-domain agent contract; cross-domain transport has separate bridge tests."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_perception/scripts')]


@unittest.skipUnless(os.environ.get('EDGEAI_TEST_ROBOT_AGENTS')=='1','Opt-in isolated ROS process test')
class RobotAgents(unittest.TestCase):
    def test_remote_stage_admits_search_and_rescue_membership(self):
        import importlib.util
        import threading
        from types import SimpleNamespace
        from rclpy.action import GoalResponse
        spec=importlib.util.spec_from_file_location('deployment_stage_manager',
            ROOT/'src/edgeai_mission/scripts/stage_manager.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        owner=SimpleNamespace(shutting_down=threading.Event(),remote=True,reservation=threading.Lock())
        for operation in ('activate_search','activate_rescue','export_targets'):
            result=module.StageManager.goal(owner,SimpleNamespace(operation=operation,timeout_sec=10.))
            self.assertEqual(result,GoalResponse.ACCEPT)
            owner.reservation.release()

    def test_four_owners_and_per_robot_cancellation(self):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from edgeai_interfaces.action import ManageStage
        from edgeai_runtime.deployment import robot_bundle
        from aruco_targets import Targets
        from rclpy.parameter import Parameter
        from observation_transport import encode_observation
        import numpy as np
        self.assertEqual(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'),'LOCALHOST')
        processes=[];logs=[];clients=[];handles=[];agents=[];executor=None;thread=None
        rclpy.init()
        node=rclpy.create_node('robot_agent_contract')
        registry=Targets(parameter_overrides=[Parameter('observation_role',value='registry'),
            Parameter('camera_robots',value='robot1,robot2,robot3,robot4'),
            Parameter('map_anchoring',value='map')])
        agents=[];executor=None;thread=None
        def wait_for(predicate, timeout=30.):
            end=time.monotonic()+timeout
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.02)
                rclpy.spin_once(registry,timeout_sec=.02)
                if predicate():return
                failed=[p.returncode for p in processes if p.poll() is not None]
                if failed:raise AssertionError('Robot agent exited: '+str(failed))
                for handle in handles:
                    result=handle.get_result_async()
                    if result.done():self.fail('Profile exited: '+result.result().result.reason)
            for output in logs:
                output.flush()
                print(Path(output.name).read_text()[-4000:])
                for profile in Path(output.name).parent.parent.rglob('perception.log'):
                    print(str(profile)+': '+profile.read_text()[-2500:])
            self.fail('Timed out waiting for four-agent contract')
        try:
            with tempfile.TemporaryDirectory(prefix='edgeai-agents-') as temp:
                directory=Path(temp)/'session';directory.mkdir()
                robots=[f'robot{i}' for i in range(1,5)]
                config=dict(directory=str(directory),project_root=str(ROOT),use_sim_time=False,
                    deployment=dict(mode='distributed',application_domain=int(os.environ['ROS_DOMAIN_ID'])),
                    fleet=dict(robots={r:dict(namespace=r,base_frame=r+'/base_footprint',odom_frame=r+'/odom') for r in robots},
                        mapping_robots=['robot1'],search_robots=robots,rescue_robots=robots,localization_robots=robots),
                    perception=dict(panel_size_m=.2,dictionary='DICT_4X4_50',marker_size_m=.16),
                    required_targets=[dict(id=1,type='single')])
                path=directory/'mission-runtime.json';path.write_text(json.dumps(config))
                # Only geometry is needed by the optional local suspect detector.
                (directory/'nav2-runtime.yaml').write_text('global_costmap:\n  global_costmap:\n    ros__parameters:\n      footprint: "[[-0.2,-0.2],[0.2,-0.2],[0.2,0.2],[-0.2,0.2]]"\n')
                def snapshot(_, response):
                    response.success=True;response.message=json.dumps(robot_bundle(config));return response
                node.create_service(Trigger,'/mapping/runtime/robot_snapshot',snapshot)
                states={}
                latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
                for robot in robots:
                    node.create_subscription(String,'/'+robot+'/runtime/state',
                        lambda msg,r=robot:states.update({r:json.loads(msg.data)}),latched)
                    output=(directory/(robot+'.log')).open('w');logs.append(output)
                    # Exercise ownership/action semantics in one isolated test DDS domain.
                    # Production runtime.py correctly assigns separate robot domains; transport
                    # discovery is covered by test_four_bridges_ros rather than assumed here.
                    from scripts.deployment.runtime import bootstrap
                    import importlib.util
                    spec=importlib.util.spec_from_file_location('runtime_agent', ROOT/'src/edgeai_runtime/scripts/robot_agent.py')
                    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
                    local=bootstrap(config, ROOT, Path(temp)/robot/'session', robot)
                    agents.append(module.RobotAgent(json.loads(local.read_text()),robot))
                from rclpy.executors import MultiThreadedExecutor
                import threading
                executor=MultiThreadedExecutor(num_threads=8)
                for agent in agents:executor.add_node(agent)
                thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
                wait_for(lambda:len(states)==4)
                for robot in robots:
                    self.assertEqual(set(states[robot]['robots']),{robot})
                    client=ActionClient(node,ManageStage,'/'+robot+'/runtime/run_profile');clients.append(client)
                    wait_for(client.server_is_ready)
                    future=client.send_goal_async(ManageStage.Goal(operation='session:perception'))
                    wait_for(future.done);handle=future.result();self.assertTrue(handle.accepted);handles.append(handle)
                wait_for(lambda:all('perception' in states[r]['profiles'] and
                    states[r]['profiles']['perception']['running'] for r in robots))
                for robot in robots:
                    wait_for(lambda r=robot: any(name=='/'+r+'/perception/set_enabled'
                        for name,_ in node.get_service_names_and_types()))
                # No registry camera subscriptions: only robot detectors own image inputs.
                self.assertFalse(registry.camera_inputs)
                cancel=handles[1].cancel_goal_async();wait_for(cancel.done)
                result=handles[1].get_result_async();wait_for(result.done)
                wait_for(lambda:'perception' not in states['robot2']['profiles'])
                self.assertTrue(states['robot1']['profiles']['perception']['running'])
                self.assertTrue(states['robot3']['profiles']['perception']['running'])
                self.assertTrue(states['robot4']['profiles']['perception']['running'])
        finally:
            for agent in agents:agent.close()
            if executor is not None:executor.shutdown()
            if thread is not None:thread.join(timeout=5.)
            for agent in agents:agent.destroy_node()
            for handle in handles:
                try:handle.cancel_goal_async()
                except Exception:pass
            for process in processes:process.terminate()
            for process in processes:
                try:process.wait(timeout=20.)
                except subprocess.TimeoutExpired:
                    import signal
                    os.killpg(process.pid,signal.SIGKILL);process.wait()
            for output in logs:output.close()
            for client in clients:client.destroy()
            registry.destroy_node();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
