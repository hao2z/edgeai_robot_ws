"""Opt-in: four namespace owners through a real local Zenoh router."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/remote'))
from bridge_config import make_config, REMOTE_CYCLONEDDS_URI
from mission_routes import routes


@unittest.skipUnless(os.environ.get('EDGEAI_TEST_FOUR_BRIDGES')=='1','Opt-in loopback bridge test')
class FourBridges(unittest.TestCase):
    def test_telemetry_and_service_are_forwarded_once_per_owner(self):
        self.exchange()

    def test_live_state_accepts_volatile_bridge_writer(self):
        self.exchange(durable=False)

    def exchange(self, durable=True):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import StaticTransformBroadcaster
        from tf2_msgs.msg import TFMessage
        from static_transforms import retain_static_transforms
        self.assertEqual(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'),'LOCALHOST')
        binary=Path.home()/'.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds'
        self.assertTrue(binary.is_file())
        contexts=[];executors=[];processes=[];files=[]
        with tempfile.TemporaryDirectory(prefix='edgeai-four-bridges-') as temporary:
            d=Path(temporary);token=d/'key';token.write_text('isolated-test-only')
            robots=[f'robot{i}' for i in range(1,5)]
            cfg=dict(deployment=dict(mode='distributed'),fleet=dict(robots={r:{} for r in robots},localization_robots=robots))
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
            endpoint=f'tcp/127.0.0.1:{port}'
            try:
                domains=[181,183,185,187]
                for domain in domains+[190]:
                    context=Context();rclpy.init(context=context,domain_id=domain);contexts.append(context)
                    executor=SingleThreadedExecutor(context=context);executors.append(executor)
                sources=[]
                for index in range(len(domains)):
                    source=rclpy.create_node('bridge_fixture_source_'+str(index),context=contexts[index])
                    executors[index].add_node(source);sources.append(source)
                dest=rclpy.create_node('bridge_fixture_remote',context=contexts[-1])
                executors[-1].add_node(dest)
                received={r:[] for r in robots};counts={r:0 for r in robots}
                retained=retain_static_transforms(dest)
                fixed=[]
                for index,robot in enumerate(robots):
                    broadcaster=StaticTransformBroadcaster(sources[index]);fixed.append(broadcaster)
                    transform=TransformStamped();transform.header.frame_id=robot+'/base_footprint'
                    transform.child_frame_id=robot+'/base_link';transform.transform.rotation.w=1.
                    broadcaster.sendTransform([transform])
                publishers={r:sources[i].create_publisher(String,'/'+r+'/navigation_authority/state',
                            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE))
                            for i,r in enumerate(robots)}
                clients={}
                for index,robot in enumerate(robots):
                    source=sources[index]
                    dest.create_subscription(String,'/'+robot+'/navigation_authority/state',
                        lambda message,r=robot:received[r].append(message.data),
                        QoSProfile(depth=1))
                    def service(_,response,r=robot):
                        counts[r]+=1;response.success=True;response.message=r;return response
                    source.create_service(Trigger,'/'+robot+'/runtime/restart_navigation',service)
                    clients[robot]=dest.create_client(Trigger,'/'+robot+'/runtime/restart_navigation')
                peer_client=sources[0].create_client(Trigger,'/robot4/runtime/restart_navigation')
                self.assertTrue(all(not client.service_is_ready() for client in clients.values()))
                plans=[('remote',190,{})]+[('local',domain,{}) for domain in domains]
                for index,(role,domain,allow) in enumerate(plans):
                    path=d/f'bridge-{index}.json'
                    path.write_text(json.dumps(make_config(role,domain,endpoint,token,allow)))
                    output=(d/f'bridge-{index}.log').open('w');files.append(output)
                    environment=dict(os.environ,ROS_DISTRO='jazzy',RUST_LOG='warn',
                                     ROS_DOMAIN_ID=str(domain),
                                     CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI)
                    processes.append(subprocess.Popen([str(binary),'-c',str(path)],env=environment,
                        stdout=output,stderr=subprocess.STDOUT))
                    if role=='remote':
                        end=time.monotonic()+10
                        while True:
                            try:
                                with socket.create_connection(('127.0.0.1',port),timeout=.2):break
                            except OSError:
                                if processes[-1].poll() is not None or time.monotonic()>end:
                                    self.fail('Router failed to listen')
                                time.sleep(.05)
                expected_stopped=set()
                def spin_until(predicate,timeout=30):
                    end=time.monotonic()+timeout
                    while time.monotonic()<end:
                        for executor in executors:executor.spin_once(timeout_sec=.01)
                        if predicate():return
                        if any(p.poll() is not None and p not in expected_stopped for p in processes):break
                    for output in files:
                        output.flush();print(Path(output.name).read_text()[-2500:])
                    self.fail('Four-bridge exchange timed out')
                spin_until(lambda:all(c.service_is_ready() for c in clients.values()) and
                           all(p.get_subscription_count()>0 for p in publishers.values()))
                futures={r:c.call_async(Trigger.Request()) for r,c in clients.items()}
                for robot,publisher in publishers.items():publisher.publish(String(data=robot))
                spin_until(lambda:all(f.done() for f in futures.values()) and all(received.values()))
                # Let an accidental loop/duplicate surface, without publishing more.
                end=time.monotonic()+1.
                while time.monotonic()<end:
                    for executor in executors:executor.spin_once(timeout_sec=.01)
                for robot in robots:
                    self.assertEqual(futures[robot].result().message,robot)
                    self.assertEqual(counts[robot],1)
                    self.assertEqual(received[robot],[robot])
                spin_until(lambda:peer_client.service_is_ready())
                peer_future=peer_client.call_async(Trigger.Request())
                spin_until(peer_future.done)
                self.assertEqual(peer_future.result().message,'robot4')
                self.assertEqual(counts['robot4'],2)
                # Late listeners must recover all fixed robot frames, even
                # though the bridge exposes one DDS writer for /tf_static.
                late=set()
                dest.create_subscription(TFMessage,'/tf_static',lambda m:late.update(
                    t.child_frame_id for t in m.transforms),
                    QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                spin_until(lambda:all(r+'/base_link' in late for r in robots))
                # The first robot is not a gateway or management dependency.
                expected_stopped.add(processes[1])
                processes[1].terminate()
                processes[1].wait(timeout=5)
                survivor=sources[2].create_client(Trigger,'/robot4/runtime/restart_navigation')
                spin_until(survivor.service_is_ready)
                survivor_result=survivor.call_async(Trigger.Request())
                publishers['robot2'].publish(String(data='robot2-after-robot1-offline'))
                spin_until(lambda:survivor_result.done() and 'robot2-after-robot1-offline' in received['robot2'])
                self.assertEqual(survivor_result.result().message,'robot4')
                self.assertEqual(counts['robot4'],3)
            finally:
                for process in processes:process.terminate()
                for process in processes:
                    try:process.wait(timeout=5)
                    except subprocess.TimeoutExpired:process.kill();process.wait()
                for output in files:output.close()
                for executor in executors:
                    for node in executor.get_nodes():node.destroy_node()
                    executor.shutdown()
                for context in contexts:rclpy.shutdown(context=context)


if __name__=='__main__':unittest.main()
