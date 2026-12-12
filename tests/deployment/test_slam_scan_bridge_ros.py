"""Opt-in ROS/Zenoh transport test in four loopback-only DDS domains."""
from contextlib import ExitStack
from functools import partial
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/remote'))
from bridge_config import REMOTE_CYCLONEDDS_URI, make_config
from mission_routes import routes


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


@unittest.skipUnless(os.environ.get('EDGEAI_TEST_SCAN_BRIDGE') == '1', 'Opt-in loopback scan bridge test')
class SlamScanBridge(unittest.TestCase):
    def test_each_scan_reaches_only_other_robots_with_original_payload(self):
        import rclpy
        from edgeai_mapping_msgs.msg import LocalizedLaserScan
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.serialization import serialize_message

        self.assertEqual(os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'), 'LOCALHOST')
        self.assertEqual(os.environ.get('CYCLONEDDS_URI'), REMOTE_CYCLONEDDS_URI)
        self.assertEqual(os.environ.get('RMW_IMPLEMENTATION'), 'rmw_cyclonedds_cpp')
        binary = Path(os.environ.get('EDGEAI_BRIDGE_BINARY',
                                    Path.home() / '.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds'))
        robots = ('alpha', 'robot4', 'scout_7')
        robot_domains = dict(zip(robots, (141, 145, 149)))
        coordinator_domain = 153
        config = dict(fleet=dict(localization_robots=robots), deployment=dict(mode='distributed'))
        executors, processes, logs = [], [], []
        received = {robot: [] for robot in robots}
        probes_seen = {robot: set() for robot in robots}

        def spin_until(predicate, timeout=25):
            end = time.monotonic() + timeout
            while time.monotonic() < end and all(p.poll() is None for p in processes):
                for executor in executors:
                    executor.spin_once(timeout_sec=0.02)
                if predicate():
                    return
            self.fail(f'Scan transport timed out. Probes received: {probes_seen}. '
                      f'Sample counts: {[len(messages) for messages in received.values()]}\n'
                      + '\n'.join(p.read_text()[-1500:] for p in logs))

        with ExitStack() as cleanup:
            directory = Path(cleanup.enter_context(tempfile.TemporaryDirectory(prefix='edgeai-scan-bridge-')))
            config_path = directory / 'mission-runtime.json'
            config_path.write_text(json.dumps(config))
            token = directory / 'key'
            token.write_text('loopback-test-only')
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]
            endpoint = f'tcp/127.0.0.1:{port}'

            def start(command, name, domain):
                log = directory / (name + '.log')
                logs.append(log)
                with log.open('w') as output:
                    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                               env=dict(os.environ, ROS_DOMAIN_ID=str(domain),
                                                        ROS_DISTRO='jazzy', RUST_LOG='warn'))
                cleanup.callback(stop, process)
                processes.append(process)

            def bridge(role, domain, robot=None):
                name = robot or 'coordinator'
                path = directory / (name + '.json')
                allow = routes(config, role, robot, shared=robot == robots[0])
                path.write_text(json.dumps(make_config(role, domain, endpoint, token, allow)))
                start([str(binary), '-c', str(path)], name, domain)

            def listening():
                try:
                    with socket.create_connection(('127.0.0.1', port), timeout=0.1):
                        return True
                except OSError:
                    time.sleep(0.02)
                    return False

            bridge('remote', coordinator_domain)
            spin_until(listening)
            start([sys.executable, str(ROOT / 'scripts/remote/slam_scan_router.py'),
                   '--config', str(config_path)], 'scan-router', coordinator_domain)
            publishers, subscribers = {}, {}
            def receive(robot, message):
                if message.scan.header.stamp.sec == 0:
                    probes_seen[robot].add(message.scan.header.frame_id)
                else:
                    received[robot].append(message)

            for robot, domain in robot_domains.items():
                context = Context()
                rclpy.init(context=context, domain_id=domain)
                cleanup.callback(rclpy.try_shutdown, context=context)
                node = rclpy.create_node('fixture_' + robot, context=context)
                cleanup.callback(node.destroy_node)
                executor = SingleThreadedExecutor(context=context)
                cleanup.callback(executor.shutdown)
                executor.add_node(node)
                executors.append(executor)
                publishers[robot] = node.create_publisher(
                    LocalizedLaserScan, f'/{robot}/slam/outgoing_scan', 10)
                subscribers[robot] = node.create_subscription(
                    LocalizedLaserScan, f'/{robot}/slam/incoming_scan',
                    partial(receive, robot), 10)
                bridge('local', domain, robot)

            spin_until(lambda: all(pub.get_subscription_count() for pub in publishers.values())
                       and all(sub.get_publisher_count() for sub in subscribers.values()))
            # Local DDS matching can precede completion of Zenoh discovery.
            def paths_ready():
                for robot, publisher in publishers.items():
                    probe = LocalizedLaserScan()
                    probe.scan.header.frame_id = robot
                    publisher.publish(probe)
                return all(set(robots) - {robot} <= probes_seen[robot] for robot in robots)

            spin_until(paths_ready)
            expected = {}
            for index, (robot, publisher) in enumerate(publishers.items(), start=1):
                message = LocalizedLaserScan()
                message.scan.header.frame_id = robot + '/laser'
                message.scan.header.stamp.sec = index
                message.scan.header.stamp.nanosec = 123
                message.scan.ranges = [float(index)]
                message.scanner_offset.header.frame_id = robot + '/base'
                message.scanner_offset.child_frame_id = robot + '/laser'
                message.scanner_offset.header.stamp.sec = index + 1
                message.pose.header.frame_id = 'map'
                message.pose.header.stamp.sec = index + 2
                message.pose.pose.pose.position.x = float(index)
                expected[robot] = serialize_message(message)
                publisher.publish(message)

            spin_until(lambda: all(len(messages) >= len(robots) - 1 for messages in received.values()))
            end = time.monotonic() + 1
            spin_until(lambda: time.monotonic() >= end, timeout=3)
            for robot, messages in received.items():
                self.assertCountEqual(
                    list(set(serialize_message(message) for message in messages)),
                    [payload for source, payload in expected.items() if source != robot],
                )


if __name__ == '__main__':
    unittest.main()
