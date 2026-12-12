"""Real Nav2 lifecycle manager transitions, in an isolated ROS domain; no motion."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import GetState, ChangeState

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_navigation')]
from edgeai_runtime.robot_runtime import RobotRuntime


class RuntimeLifecycleROS(unittest.TestCase):
    def test_real_manager_pause_resume_cleaned_and_mixed_repair(self):
        rclpy.init()
        node=rclpy.create_node('runtime_lifecycle_probe')
        executor=MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
        processes=[]
        try:
            with tempfile.TemporaryDirectory() as temporary:
                folder=Path(temporary)
                (folder/'map.pgm').write_bytes(b'P5\n4 4\n255\n'+bytes([254])*16)
                (folder/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
                with (folder/'nodes.log').open('w+') as log:
                    def launch(args):
                        process=subprocess.Popen(args,stdout=log,stderr=log,start_new_session=True)
                        processes.append(process)
                    nodes=['first','second']
                    for name in nodes:
                        launch(['ros2','run','nav2_map_server','map_server','--ros-args',
                            '-r','__ns:=/probe','-r','__node:='+name,
                            '-p','yaml_filename:='+str(folder/'map.yaml')])
                    launch(['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args',
                        '-r','__ns:=/probe','-r','__node:=manager',
                        '-p','autostart:=false','-p','bond_timeout:=0.0',
                        '-p','node_names:=[first,second]'])
                    owner=RobotRuntime(node,dict(fleet=dict(robots=[],mapping_robots=[],
                        search_robots=[],localization_robots=[])),Mock(),ReentrantCallbackGroup())
                    deadline=time.monotonic()+40.
                    def states():
                        return [owner.call(GetState,'/probe/'+n+'/get_state',GetState.Request(),deadline).current_state.id for n in nodes]
                    try:
                        self.assertEqual(states(),[1,1])
                        owner.manager_state('probe','manager',nodes,deadline)
                        self.assertEqual(states(),[3,3])
                        owner.manager_state('probe','manager',nodes,deadline,enabled=False)
                        self.assertEqual(states(),[2,2])
                        owner.manager_state('probe','manager',nodes,deadline)
                        self.assertEqual(states(),[3,3])
                        owner.manager_state('probe','manager',nodes,deadline,enabled=False)
                        owner.call(ChangeState,'/probe/first/change_state',ChangeState.Request(
                            transition=Transition(id=Transition.TRANSITION_CLEANUP)),deadline)
                        self.assertEqual(states(),[1,2])
                        owner.manager_state('probe','manager',nodes,deadline,restart=True)
                        self.assertEqual(states(),[3,3])
                    except Exception:
                        log.flush();log.seek(0);print(log.read());raise
        finally:
            for p in reversed(processes):
                if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
            for p in processes:
                try:p.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGKILL);p.wait()
            executor.shutdown();thread.join(timeout=3.)
            node.destroy_node();rclpy.shutdown()
