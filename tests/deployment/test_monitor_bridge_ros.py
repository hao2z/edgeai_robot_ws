"""Opt-in isolated robot -> R1 Zenoh router -> monitor transport contract."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from test_slam_scan_bridge_ros import ROOT, REMOTE_CYCLONEDDS_URI, make_config, routes, stop


@unittest.skipUnless(os.getenv('EDGEAI_TEST_MONITOR_BRIDGE')=='1','Opt-in monitor bridge test')
class MonitorBridge(unittest.TestCase):
    def test_subscription_reaches_robot_via_unrestricted_router(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String
        config=dict(fleet=dict(localization_robots=['alpha', 'beta']),deployment=dict(mode='distributed'))
        binary=Path(os.environ.get('EDGEAI_BRIDGE_BINARY',
            Path.home()/'.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds'))
        seen=[];leaked=[];executors=[];processes=[];logs=[]
        incoming=[];forbidden=[]
        with ExitStack() as cleanup:
            env=dict(os.environ,CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,
                RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
            for name in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):env.pop(name,None)
            cleanup.enter_context(patch.dict(os.environ,env,clear=True))
            directory=Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
            token=directory/'key';token.write_text('loopback-test-only')
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
            endpoint=f'tcp/127.0.0.1:{port}'
            config['deployment'].update(r1_endpoint=endpoint, application_domain=161, coordinator_domain=165)
            source=directory/'mission-runtime.json';source.write_text(json.dumps(config))
            nodes=[]
            for domain in (161,165,169):
                context=Context();rclpy.init(context=context,domain_id=domain)
                cleanup.callback(rclpy.try_shutdown,context=context)
                node=rclpy.create_node('fixture_'+str(domain),context=context)
                cleanup.callback(node.destroy_node);nodes.append(node)
                executor=SingleThreadedExecutor(context=context);executor.add_node(node)
                cleanup.callback(executor.shutdown);executors.append(executor)
            publisher=nodes[0].create_publisher(String,'/alpha/custom/debug',10)
            nodes[1].create_subscription(String,'/alpha/custom/debug',lambda m:leaked.append(m.data),10)
            nodes[2].create_subscription(String,'/alpha/custom/debug',lambda m:seen.append(m.data),10)
            # Unrestricted bridges carry requested robot and R1 topics to monitoring.
            downlink=nodes[1].create_publisher(String,'/alpha/slam/incoming_scan',10)
            nodes[0].create_subscription(String,'/alpha/slam/incoming_scan',lambda m:incoming.append(m.data),10)
            nodes[2].create_subscription(String,'/alpha/slam/incoming_scan',lambda m:forbidden.append(m.data),10)
            for name,role,domain,allow in (
                ('r1','remote',165,routes(config,'remote')),
                ('robot','local',161,routes(config,'local','alpha',True)),
                ('monitor','local',169,None)):
                path=directory/(name+'.json');path.write_text(json.dumps(make_config(role,domain,endpoint,token,allow)))
                log_path=directory/(name+'.log');logs.append(log_path)
                log=cleanup.enter_context(log_path.open('w'))
                command = ([sys.executable, str(ROOT/'scripts/deployment/runtime.py'), 'monitor',
                    '--config', str(source), '--domain', str(domain), '--token-file', str(token),
                    '--directory', str(directory/'monitor'), '--bridge-binary', str(binary)]
                    if name == 'monitor' else [str(binary), '-c', str(path)])
                process=subprocess.Popen(command,env=dict(env,ROS_DOMAIN_ID=str(domain),ROS_DISTRO='jazzy'),stdout=log,stderr=log)
                processes.append(process)
                cleanup.callback(stop,process)
                if role=='remote':
                    deadline=time.monotonic()+8
                    while time.monotonic()<deadline:
                        try:
                            with socket.create_connection(('127.0.0.1',port),timeout=.1):break
                        except OSError:time.sleep(.05)
            deadline=time.monotonic()+20
            while time.monotonic()<deadline and (len(seen)<5 or len(incoming)<5):
                self.assertTrue(all(p.poll() is None for p in processes),
                    '\n'.join(p.read_text()[-1500:] for p in logs))
                publisher.publish(String(data='probe'))
                downlink.publish(String(data='probe'))
                for executor in executors:executor.spin_once(timeout_sec=.03)
            self.assertGreaterEqual(len(seen),5)
            self.assertGreaterEqual(len(incoming),5)
            publisher.publish(String(data='one-sample'))
            downlink.publish(String(data='one-downlink'))
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                for executor in executors:executor.spin_once(timeout_sec=.03)
            self.assertEqual(seen.count('one-sample'),1)
            self.assertEqual(incoming.count('one-downlink'),1)
            self.assertIn('probe',leaked)
            self.assertIn('probe',forbidden)
            self.assertEqual(nodes[0].count_publishers('/alpha/slam/incoming_scan'),1)
            self.assertEqual(nodes[1].count_publishers('/alpha/slam/incoming_scan'),1)
