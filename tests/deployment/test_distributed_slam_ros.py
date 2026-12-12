"""Opt-in distributed SLAM test using real nodes and loopback DDS/Zenoh."""
from contextlib import ExitStack
import base64
import json
import math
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


@unittest.skipUnless(os.getenv('EDGEAI_TEST_DISTRIBUTED_SLAM') == '1', 'Opt-in loopback SLAM test')
class DistributedSlam(unittest.TestCase):
    def test_mapping_freeze_and_round_trip(self):
        import rclpy
        from ament_index_python.packages import get_package_prefix
        from edgeai_mapping_msgs.msg import LocalizedLaserScan
        from geometry_msgs.msg import TransformStamped
        from lifecycle_msgs.msg import Transition
        from lifecycle_msgs.srv import ChangeState
        from nav_msgs.msg import OccupancyGrid
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import LaserScan
        from slam_toolbox.srv import DeserializePoseGraph
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

        robots = ('robot1', 'robot2', 'robot3')
        domains = dict(zip(robots, (141, 145, 149)))
        hub_domain = 153
        priors = {robot: [index * 0.6, index * 0.3, 0.0] for index, robot in enumerate(robots)}
        config = dict(fleet=dict(localization_robots=robots, mapping_robots=robots), deployment=dict(mode='distributed'))
        binary = Path(os.getenv('EDGEAI_BRIDGE_BINARY',
                               str(Path.home() / '.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds')))
        executable = Path(get_package_prefix('edgeai_mapping')) / 'lib/edgeai_mapping/distributed_slam_toolbox'
        environment = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                           CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI, RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                           ROS_DISTRO='jazzy', RUST_LOG='warn')
        for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY'):
            environment.pop(key, None)
        graphs, maps, inputs, outgoing, fixtures = {}, {}, {}, {}, {}
        public_maps, public_graphs, statuses, alignments = {}, {}, {}, {}
        executors, processes = [], {}
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def wait_for(predicate, label, timeout=25, tick=lambda: None):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and all(p.poll() is None for p in processes.values()):
                tick()
                for executor in executors:
                    executor.spin_once(timeout_sec=0.015)
                if predicate():
                    return
            counts = {r: (len(g['nodes']), sorted({(n['robot_id'], n['sensor_id']) for n in g['nodes']}))
                      for r, g in graphs.items()}
            self.fail(f'{label}: graphs={counts}, maps={list(maps)}, incoming={inputs}, outgoing={outgoing}\n'
                      + '\n'.join(f'{p.name}: {p.read_text(errors="replace")[-3500:]}' for p in processes))

        with ExitStack() as cleanup:
            directory = Path(cleanup.enter_context(tempfile.TemporaryDirectory(prefix='edgeai-distributed-slam-')))
            cleanup.enter_context(patch.dict(os.environ, environment, clear=True))
            for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY'):
                os.environ.pop(key, None)
            configuration = directory / 'mission.json'
            configuration.write_text(json.dumps(config))
            token = directory / 'key'
            token.write_text('loopback-test-only')
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]

            def start(name, domain, command):
                log = directory / (name + '.log')
                with log.open('w') as output:
                    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                               env=dict(environment, ROS_DOMAIN_ID=str(domain),
                                                        PYTHONPATH=os.pathsep.join(filter(None, (
                                                            str(ROOT / 'scripts/remote'), environment.get('PYTHONPATH'))))))
                processes[log] = process
                cleanup.callback(stop, process)

            def bridge(name, role, domain, owner=None):
                path = directory / (name + '.json')
                path.write_text(json.dumps(make_config(role, domain, f'tcp/127.0.0.1:{port}', token,
                                                      routes(config, role, owner, shared=owner == robots[0]))))
                start(name, domain, [str(binary), '-c', str(path)])

            def listening():
                try:
                    with socket.create_connection(('127.0.0.1', port), timeout=0.1):
                        return True
                except OSError:
                    time.sleep(0.03)
                    return False

            def call(robot, service, kind, request):
                node = fixtures[robot][0]
                client = node.create_client(kind, service if service.startswith('/') else f'/{robot}/{service}')
                try:
                    wait_for(client.service_is_ready, f'{robot}/{service} discovery')
                    future = client.call_async(request)
                    wait_for(future.done, f'{robot}/{service} response')
                    return future.result()
                finally:
                    node.destroy_client(client)

            def transform(parent, child, stamp, x=0.0, y=0.0):
                msg = TransformStamped()
                msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, stamp
                msg.transform.translation.x, msg.transform.translation.y = x, y
                msg.transform.rotation.w = 1.0
                return msg

            bridge('r1-bridge', 'remote', hub_domain)
            wait_for(listening, 'Zenoh listen')
            for robot, domain in domains.items():
                inputs[robot] = outgoing[robot] = 0
                context = Context()
                rclpy.init(context=context, domain_id=domain)
                cleanup.callback(rclpy.try_shutdown, context=context)
                node = rclpy.create_node('fixture', namespace=robot, context=context)
                cleanup.callback(node.destroy_node)
                executor = SingleThreadedExecutor(context=context)
                cleanup.callback(executor.shutdown)
                executor.add_node(node)
                executors.append(executor)
                static = StaticTransformBroadcaster(node)
                stamp = node.get_clock().now().to_msg()
                static.sendTransform([
                    transform('global_odom', robot + '/odom', stamp, *priors[robot][:2]),
                    transform(robot + '/base', robot + '/lidar', stamp, 0.1),
                ])
                fixtures[robot] = (node, static, TransformBroadcaster(node),
                                   node.create_publisher(LaserScan, 'scan', 10))
                node.create_subscription(String, 'slam_toolbox/anchor_graph',
                                         lambda msg, r=robot: graphs.update({r: json.loads(msg.data)}), durable)
                node.create_subscription(OccupancyGrid, 'slam/map',
                                         lambda msg, r=robot: maps.update({r: msg}), durable)
                node.create_subscription(OccupancyGrid, '/map',
                                         lambda msg, r=robot: public_maps.update({r: msg}), durable)
                for topic, store in (('/slam_toolbox/anchor_graph', public_graphs),
                                     ('/joint_mapping/status', statuses)):
                    node.create_subscription(String, topic, lambda msg, r=robot, s=store:
                                             s.update({r: json.loads(msg.data)}), durable)
                node.create_subscription(TransformStamped, 'slam/map_alignment',
                                         lambda msg, r=robot: alignments.update({r: msg}), durable)
                for topic, counts in (('incoming_scan', inputs), ('outgoing_scan', outgoing)):
                    node.create_subscription(LocalizedLaserScan, 'slam/' + topic,
                                             lambda _, r=robot, c=counts: c.update({r: c[r]+1}), 10)
                bridge(robot + '-bridge', 'local', domain, robot)
                params = dict(use_lifecycle_manager='true', use_sim_time='false', odom_frame='global_odom',
                              base_frame=robot + '/base', map_frame=robot + '/map', map_name=f'/{robot}/slam/map',
                              graph_export_path=str(directory / robot),
                              scan_topic=f'/{robot}/scan', scan_publish_topic=f'/{robot}/slam/outgoing_scan',
                              scan_subscribe_topic=f'/{robot}/slam/incoming_scan',
                              initial_priors_json=json.dumps(json.dumps(priors)), transform_publish_period='0.0',
                              map_update_interval='0.25', minimum_time_interval='0.0',
                              minimum_travel_distance='0.05', minimum_travel_heading='0.05',
                              use_scan_matching='true', do_loop_closing='false', use_map_saver='false',
                              max_laser_range='10.0', solver_plugin='solver_plugins::CeresSolver')
                command = [str(executable), '--ros-args', '-r', f'__ns:=/{robot}', '-r', '__node:=slam_toolbox']
                for key, value in params.items():
                    command.extend(('-p', f'{key}:={value}'))
                start(robot, domain, command)

            for robot in robots:
                for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    self.assertTrue(call(robot, 'slam_toolbox/change_state', ChangeState,
                                         ChangeState.Request(transition=Transition(id=transition))).success)

            snapshot_calls = []
            def snapshot(_, response):
                snapshot_calls.append(True)
                response.success = True
                return response

            fixtures[robots[0]][0].create_service(Trigger, '/mapping/runtime/robot_snapshot', snapshot)
            for robot in robots[1:]:
                self.assertTrue(call(robot, '/mapping/runtime/robot_snapshot', Trigger, Trigger.Request()).success)
            self.assertEqual(len(snapshot_calls), len(robots) - 1)

            step = 0
            next_scan = 0.0

            def feed(active):
                nonlocal step, next_scan
                if time.monotonic() < next_scan:
                    return
                next_scan = time.monotonic() + 0.15
                displacement = 0.18 * (step % 9)
                step += 1
                for robot in active:
                    node, _, dynamic, publisher = fixtures[robot]
                    stamp = node.get_clock().now().to_msg()
                    dynamic.sendTransform(transform(robot + '/odom', robot + '/base', stamp, displacement))
                    x, y, _ = priors[robot]
                    x += displacement + 0.1
                    scan = LaserScan()
                    scan.header.frame_id, scan.header.stamp = robot + '/lidar', stamp
                    scan.angle_min, scan.angle_max, scan.angle_increment = -1.5, 1.5, 0.01
                    scan.range_min, scan.range_max = 0.05, 10.0
                    for beam in range(301):
                        angle = scan.angle_min + beam * scan.angle_increment
                        dx, dy = math.cos(angle), math.sin(angle)
                        rx = ((4.5 if dx > 0 else -2.5) - x) / dx if abs(dx) > 1e-9 else math.inf
                        ry = ((3.5 if dy > 0 else -2.0) - y) / dy if abs(dy) > 1e-9 else math.inf
                        scan.ranges.append(min(rx, ry))
                    publisher.publish(scan)

            def sensor_owners(nodes):
                return {node['sensor_id'].lstrip('/').split('/')[0] for node in nodes}

            def valid_map(msg, frame):
                return (msg is not None and msg.header.frame_id == frame and
                        msg.info.width * msg.info.height == len(msg.data) > 0 and
                        0 in msg.data and 100 in msg.data)

            # Establish local mapping before testing peer fusion.
            for robot in robots:
                wait_for(lambda: outgoing[robot] > 0, f'{robot} first accepted scan',
                         tick=lambda: feed((robot,)))
            start('router', hub_domain, [sys.executable, str(ROOT / 'scripts/remote/slam_scan_router.py'),
                                         '--config', str(configuration)])
            start('mapping-hub', hub_domain, [sys.executable, '-c',
                  'import json, sys, rclpy; from rclpy.executors import MultiThreadedExecutor; '
                  'from distributed_mapping_hub import DistributedMappingHub; '
                  'rclpy.init(args=[]); node = DistributedMappingHub(json.load(open(sys.argv[1]))); '
                  'executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node); executor.spin()',
                  str(configuration)])
            wait_for(lambda: all(sensor_owners(graphs.get(r, {}).get('nodes', ())) == set(robots)
                                 and valid_map(maps.get(r), r + '/map') for r in robots),
                     'peer graphs and occupancy grids', timeout=40, tick=lambda: feed(robots))
            for robot in robots:
                with self.subTest(graph_robot_ids=robot):
                    self.assertEqual({n['robot_id'] for n in graphs[robot]['nodes']}, set(robots))

            target = robots[0]
            result = call(target, 'slam_toolbox/finalize_anchors', Trigger, Trigger.Request())
            self.assertTrue(result.success, result.message)
            frozen = json.loads(result.message)
            self.assertTrue(frozen['finalized'])
            self.assertEqual(sensor_owners(frozen['nodes']), set(robots))
            count = inputs[target]
            wait_for(lambda: inputs[target] >= count + 4 and
                     graphs[target]['revision'] >= frozen['revision'] + 2,
                     'post-finalize peer traffic and graph snapshots', tick=lambda: feed(robots[1:]))
            self.assertTrue(graphs[target]['finalized'])
            self.assertEqual(graphs[target]['nodes'], frozen['nodes'])

            wait_for(lambda: all(valid_map(public_maps.get(r), 'map') and
                                 statuses.get(r, {}).get('alignment_accepted') and
                                 r in alignments and r in public_graphs for r in robots),
                     'R1 public maps, graphs and alignments on every robot', tick=lambda: feed(robots[1:]))
            for robot, transform_msg in alignments.items():
                self.assertEqual(transform_msg.header.frame_id, 'map')
                self.assertEqual(transform_msg.child_frame_id, robot + '/map')
                self.assertTrue(math.isfinite(transform_msg.transform.translation.x))
                self.assertTrue(math.isfinite(transform_msg.transform.translation.y))
            result = call(target, '/slam_toolbox/finalize_anchors', Trigger, Trigger.Request())
            self.assertTrue(result.success, result.message)
            frozen = json.loads(result.message)
            self.assertEqual(frozen['frame_id'], 'map')
            wait_for(lambda: all(graphs[r]['finalized'] and
                                 public_graphs[r].get('finalized') and statuses[r].get('frozen')
                                 for r in robots), 'public freeze reaches every robot')
            for robot in robots:
                self.assertEqual(public_graphs[robot]['nodes'], frozen['nodes'])
            result = call(target, '/slam_toolbox/export_graph', Trigger, Trigger.Request())
            self.assertTrue(result.success, result.message)
            filename = str(directory / target)
            payload=json.loads(result.message)
            self.assertEqual(payload['encoding'],'base64')
            for suffix in ('.posegraph', '.data'):
                Path(filename+suffix).write_bytes(base64.b64decode(payload[suffix],validate=True))
                self.assertGreater(Path(filename + suffix).stat().st_size, 0)
            from edgeai_mapping.graph_storage import stage_graph
            storage,staged=stage_graph(filename)
            cleanup.callback(storage.cleanup)
            for suffix in ('.posegraph','.data'):
                self.assertEqual(Path(str(staged)+suffix).read_bytes(),Path(filename+suffix).read_bytes())
            filename=str(staged)
            # A fresh process has no sensor registry left over from mapping.
            reader = 'archive_reader'
            context = Context()
            rclpy.init(context=context, domain_id=157)
            cleanup.callback(rclpy.try_shutdown, context=context)
            node = rclpy.create_node('fixture', namespace=reader, context=context)
            cleanup.callback(node.destroy_node)
            executor = SingleThreadedExecutor(context=context)
            cleanup.callback(executor.shutdown)
            executor.add_node(node)
            executors.append(executor)
            fixtures[reader] = (node,)
            node.create_subscription(String, 'slam_toolbox/anchor_graph',
                                     lambda msg: graphs.update({reader: json.loads(msg.data)}), durable)
            start(reader, 157, [str(executable), '--ros-args', '-r', f'__ns:=/{reader}',
                                '-r', '__node:=slam_toolbox', '-p', 'use_lifecycle_manager:=true',
                                '-p', 'use_map_saver:=false', '-p', 'map_name:=archive_map',
                                '-p', f'map_frame:={reader}/map'])
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                self.assertTrue(call(reader, 'slam_toolbox/change_state', ChangeState,
                                     ChangeState.Request(transition=Transition(id=transition))).success)
            call(reader, 'slam_toolbox/deserialize_map', DeserializePoseGraph,
                 DeserializePoseGraph.Request(filename=filename,
                                              match_type=DeserializePoseGraph.Request.START_AT_FIRST_NODE))
            def restored_graph():
                actual = graphs.get(reader, {}).get('nodes', ())
                fingerprint = lambda nodes: {(n['robot_id'], n['sensor_id'], n['stamp_ns']) for n in nodes}
                return bool(actual) and fingerprint(actual) == fingerprint(frozen['nodes'])

            wait_for(restored_graph, 'round-trip graph with all peer scans')


if __name__ == '__main__':
    unittest.main()
