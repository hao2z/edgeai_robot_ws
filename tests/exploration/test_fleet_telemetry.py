"""Pure wire contracts and an optional, isolated three-robot ROS relay test."""
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_navigation'),
               str(ROOT/'scripts/remote')]
from edgeai_tasks.fleet_telemetry import (
    MESSAGE_FIELDS, LocalTelemetry, fleet_members, make_row, quality_ratio,
    scan_map_ratio, stamp_dict, stamp_seconds, valid_frame, validate_messages,
)
from telemetry_receiver import selected_rows, create_receiver


def config(directory='/tmp/relay-session'):
    robots = {robot: dict(namespace=ns, base_frame=ns+'/base_footprint', odom_frame=ns+'/odom')
              for robot, ns in (('scout', 'alpha'), ('porter', 'beta'), ('watcher', 'gamma'))}
    return dict(directory=directory, fleet=dict(robots=robots, localization_robots=list(robots)),
                localization=dict(backend='slam'), telemetry=dict(publish_hz=10., quality_hz=1.))


def message(frame, sec=10, nano=123):
    return NS(header=NS(frame_id=frame, stamp=NS(sec=sec, nanosec=nano)))


class WireContracts(unittest.TestCase):
    def test_configured_ids_and_namespaces_are_distinct(self):
        members = fleet_members(config())
        self.assertEqual(list(members), ['scout', 'porter', 'watcher'])
        self.assertEqual(members['porter']['namespace'], 'beta')
        bad = config()
        bad['fleet']['robots']['porter']['namespace'] = 'alpha'
        with self.assertRaises(ValueError):
            fleet_members(bad)

    def test_frames_and_timestamps_reject_invalid_data(self):
        for frame in ('', '/map', 'alpha//base', 'alpha/../base', 'alpha/base frame'):
            self.assertFalse(valid_frame(frame))
        self.assertTrue(valid_frame('alpha/camera_optical'))
        self.assertEqual(stamp_dict(NS(sec=2, nanosec=123)), dict(sec=2, nanosec=123))
        for stamp in ({'sec': 2, 'nanosec': 10**9}, {'sec': 2., 'nanosec': 0}, {}):
            with self.assertRaises(ValueError):
                stamp_seconds(stamp)

    def test_missing_rows_include_all_flags_without_serialized_sensor_data(self):
        row = make_row(fleet_members(config())['scout'], {}, None)
        self.assertTrue(all(value is False for value in row['flags'].values()))
        self.assertEqual(row['messages'], {})
        self.assertEqual(row['stamps'], {})
        self.assertFalse(row['quality']['valid'])

    def test_wire_keeps_original_time_and_never_encodes_scan_or_map(self):
        spec = fleet_members(config())['scout']
        odom = message('alpha/odom'); odom.child_frame_id = spec['base_frame']
        scan = message('alpha/laser', 9, 20)
        grid = message('map', 1, 30)
        with patch('edgeai_tasks.fleet_telemetry.encode_message', return_value='cdr'):
            row = make_row(spec, {'odom': odom}, None, scan=scan, grid=grid)
        self.assertEqual(row['stamps']['odom'], dict(sec=10, nanosec=123))
        self.assertEqual(row['stamps']['scan'], dict(sec=9, nanosec=20))
        self.assertEqual(set(row['messages']), {'odom'})
        self.assertTrue(row['flags']['scan']); self.assertTrue(row['flags']['map'])

    def test_transform_allowlist_uses_real_camera_frame_and_single_parent_chain(self):
        spec = fleet_members(config())['scout']
        camera = message('alpha/actual_optical_frame')
        samples = {'camera': camera}
        for name, parent, child in (('map_odom_tf', 'map', 'alpha/odom'),
                                    ('odom_base_tf', 'alpha/odom', 'alpha/base_footprint'),
                                    ('camera_tf', 'alpha/base_footprint', camera.header.frame_id)):
            tf = message(parent); tf.child_frame_id = child
            samples[name] = tf
        validate_messages(spec, samples)
        for field in ('map_odom_tf', 'odom_base_tf', 'camera_tf'):
            bad = copy.deepcopy(samples); bad[field].child_frame_id = 'other_robot/base'
            with self.assertRaises(ValueError):
                validate_messages(spec, bad)
        samples['camera_tf'].header.frame_id = 'map'
        with self.assertRaises(ValueError):
            validate_messages(spec, samples)

    def test_quality_missing_stale_future_and_nonfinite_are_explicit(self):
        quality = dict(valid=True, ratio=.8, stamp=dict(sec=10, nanosec=0))
        self.assertEqual(quality_ratio(quality, 11., 2.), .8)
        for q, now in ((None, 11), ([], 11), (dict(valid=False, reason='no map'), 11),
                       (quality, 13), (quality, 9), (dict(quality, ratio=math.nan), 11),
                       (dict(quality, ratio=True), 11)):
            with self.assertRaises(ValueError):
                quality_ratio(q, now, 2.)
        self.assertEqual(quality['stamp'], dict(sec=10, nanosec=0))

    def test_session_filter_missing_robot_and_flags(self):
        members = fleet_members(config())
        payload = dict(version=1, session_id='relay-session', stamp=dict(sec=10, nanosec=0), robots={})
        self.assertIsNone(selected_rows(payload, 'other-session', members))
        rows = selected_rows(payload, 'relay-session', members)
        self.assertEqual(set(rows), set(members))
        self.assertTrue(all(not row['quality']['valid'] for row in rows.values()))
        row = make_row(members['scout'], {}, None)
        row['flags']['odom'] = True; payload['robots']['scout'] = row
        with self.assertRaisesRegex(ValueError, 'flags'):
            selected_rows(payload, 'relay-session', members)

    def test_scan_match_retains_endpoint_and_minimum_ray_rules(self):
        point = NS(x=0., y=0.)
        grid = NS(info=NS(resolution=.1, width=30, height=30,
                  origin=NS(position=point, orientation=NS(x=0., y=0., z=0., w=1.))), data=[100]*900)
        scan = NS(ranges=[1.]*60, range_min=.1, range_max=5., angle_min=0., angle_increment=0.)
        self.assertEqual(scan_map_ratio(scan, grid, [1., 1., 0.], .18), 1.)
        scan.ranges = [1.]*14
        self.assertEqual(scan_map_ratio(scan, grid, [1., 1., 0.], .18), 0.)


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'ROS unavailable')
class RosRelay(unittest.TestCase):
    def test_three_robot_relay_across_two_isolated_domains(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rclpy.time import Time
        from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry, OccupancyGrid
        from sensor_msgs.msg import CameraInfo, LaserScan
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener
        from edgeai_tasks.localization_runtime import LocalizationRuntime

        remote_domain = int(os.environ.get('ROS_DOMAIN_ID', '221'))
        rclpy.init(domain_id=remote_domain)
        local_context = Context(); local_context.init(domain_id=(remote_domain+1) % 230)
        nodes = []; relay = None
        try:
            with tempfile.TemporaryDirectory(prefix='telemetry-') as directory:
                c = config(directory)
                c['fleet']['mapping_robots'] = list(c['fleet']['localization_robots'])
                c['remote_execution'] = True
                Path(directory, 'mission-runtime.json').write_text(json.dumps(c))
                source = Node('relay_source', context=local_context); nodes.append(source)
                owner = Node('relay_owner', context=local_context); nodes.append(owner)
                receiver = create_receiver(c); nodes.append(receiver)
                probe = Node('relay_probe'); nodes.append(probe)
                runtime = LocalizationRuntime(directory, dict(backend='slam',
                    localization_namespaces=['alpha', 'beta', 'gamma'], max_data_age_s=.5))
                nodes.append(runtime)
                self.assertTrue(runtime.remote_execution)
                topics = {sub.topic_name for sub in runtime.subscriptions}
                self.assertFalse(any(topic.endswith('/scan') for topic in topics))
                self.assertNotIn('/map', topics)
                self.assertFalse(runtime.initial_pubs); self.assertFalse(runtime.peer_pubs)
                self.assertFalse(runtime.nomotion)
                amcl = LocalizationRuntime(directory, dict(backend='amcl', localization_namespaces=['alpha']),
                                           node_name='remote_amcl_probe')
                try:
                    self.assertFalse(amcl.nomotion)
                    self.assertIn('/alpha/amcl_pose', {sub.topic_name for sub in amcl.subscriptions})
                    self.assertFalse(amcl.initial_pubs); self.assertFalse(amcl.peer_pubs)
                finally:
                    amcl.destroy_node()
                with patch('edgeai_tasks.localization_runtime.subprocess.Popen') as launch:
                    with self.assertRaisesRegex(RuntimeError, 'owned locally'):
                        runtime.start_localization([0, 0, 0], None)
                    launch.assert_not_called()

                relay = LocalTelemetry(owner, c)
                wire = []
                source.create_subscription(String, '/fleet/telemetry', lambda msg: wire.append(msg), 1)
                bridge_pub = probe.create_publisher(String, '/fleet/telemetry', 1)
                received = {robot: {} for robot in relay.members}
                for robot, spec in relay.members.items():
                    prefix = '/'+spec['namespace']
                    for name, kind, topic in (('odom', Odometry, '/odom'), ('camera', CameraInfo, '/camera/camera_info'),
                                               ('quality', String, '/localization_quality')):
                        probe.create_subscription(kind, prefix+topic,
                            lambda msg, r=robot, k=name: received[r].update({k: msg}),
                            1 if name == 'quality' else qos_profile_sensor_data)
                buffer = Buffer(); listener = TransformListener(buffer, probe)
                dynamic = TransformBroadcaster(source); static = StaticTransformBroadcaster(source)
                latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                pubs = {}
                for robot, spec in relay.members.items():
                    prefix = '/'+spec['namespace']
                    pubs[robot] = {name: source.create_publisher(kind, prefix+topic, qos)
                        for name, kind, topic, qos in (
                            ('odom', Odometry, '/odom', qos_profile_sensor_data),
                            ('camera', CameraInfo, '/camera/camera_info', qos_profile_sensor_data),
                            ('localization', PoseWithCovarianceStamped, '/localization_pose', latched),
                            ('scan', LaserScan, '/scan', qos_profile_sensor_data))}
                map_pub = source.create_publisher(OccupancyGrid, '/map', latched)
                grid = OccupancyGrid(); grid.header.frame_id = 'map'
                grid.info.resolution = .1; grid.info.width = grid.info.height = 40
                grid.info.origin.orientation.w = 1.; grid.data = [100]*1600

                def spin_all():
                    # Drain all robot callbacks between simulated sensor ticks.
                    for _ in range(25):
                        for n in nodes:
                            rclpy.spin_once(n, timeout_sec=0.)
                        time.sleep(.002)

                end = time.monotonic()+12
                forwarded = 0
                while time.monotonic() < end:
                    stamp = source.get_clock().now().to_msg(); grid.header.stamp = stamp; map_pub.publish(grid)
                    for robot, spec in relay.members.items():
                        odom = Odometry(); odom.header.stamp = stamp; odom.header.frame_id = spec['odom_frame']
                        odom.child_frame_id = spec['base_frame']; odom.pose.pose.orientation.w = 1.
                        odom.pose.pose.position.x = odom.pose.pose.position.y = 1.
                        camera = CameraInfo(); camera.header.stamp = stamp
                        camera.header.frame_id = spec['namespace']+'/actual_optical_frame'
                        pose = PoseWithCovarianceStamped(); pose.header.stamp = stamp
                        pose.header.frame_id = 'map'; pose.pose.pose.orientation.w = 1.
                        scan = LaserScan(); scan.header.stamp = stamp; scan.header.frame_id = spec['base_frame']
                        scan.range_min = .1; scan.range_max = 5.; scan.ranges = [1.]*60
                        for name, msg in (('odom', odom), ('camera', camera), ('localization', pose), ('scan', scan)):
                            pubs[robot][name].publish(msg)
                        map_tf = TransformStamped(); map_tf.header.stamp = stamp; map_tf.header.frame_id = 'map'
                        map_tf.child_frame_id = spec['odom_frame']; map_tf.transform.rotation.w = 1.
                        base_tf = TransformStamped(); base_tf.header = odom.header; base_tf.child_frame_id = spec['base_frame']
                        base_tf.transform.rotation.w = 1.; base_tf.transform.translation.x = base_tf.transform.translation.y = 1.
                        camera_tf = TransformStamped(); camera_tf.header.frame_id = spec['base_frame']
                        camera_tf.child_frame_id = camera.header.frame_id; camera_tf.transform.rotation.w = 1.
                        static.sendTransform(camera_tf); dynamic.sendTransform([map_tf, base_tf])
                    spin_all()
                    while forwarded < len(wire):
                        bridge_pub.publish(wire[forwarded]); forwarded += 1
                    spin_all()
                    if all('odom' in row and 'camera' in row and
                           json.loads(row.get('quality', String(data='{}')).data).get('valid') for row in received.values()):
                        break
                self.assertTrue(wire, 'No local telemetry published')
                payload = json.loads(wire[-1].data)
                self.assertEqual(set(payload['robots']), set(relay.members))
                for robot, spec in relay.members.items():
                    self.assertIn('odom', received[robot], robot)
                    self.assertIn('camera', received[robot], robot)
                    row = payload['robots'][robot]
                    self.assertIn(stamp_dict(received[robot]['odom'].header.stamp),
                        [json.loads(msg.data)['robots'][robot]['stamps'].get('odom') for msg in wire])
                    self.assertNotIn('scan', row['messages']); self.assertNotIn('map', row['messages'])
                    self.assertTrue(json.loads(received[robot]['quality'].data)['valid'],
                                    received[robot]['quality'].data)
                    # TF arrived on remote DDS, including odom used by recovery.
                    self.assertAlmostEqual(buffer.lookup_transform(spec['odom_frame'], spec['base_frame'], Time()).transform.translation.x, 1.)
                    self.assertAlmostEqual(buffer.lookup_transform('map', spec['base_frame'], Time()).transform.translation.x, 1.)
                    self.assertEqual(buffer.lookup_transform(spec['base_frame'], received[robot]['camera'].header.frame_id, Time()).header.stamp.sec, 0)
                self.assertGreater(runtime.laser_match('alpha', require_data=True), .5)
                runtime.remote_quality['alpha']['stamp'] = dict(sec=1, nanosec=0)
                with self.assertRaisesRegex(ValueError, 'stale'):
                    runtime.laser_match('alpha', require_data=True)
                # Reject another session and report a missing robot explicitly.
                last = receiver.last_stamp
                bad = copy.deepcopy(payload)
                bad['stamp']['sec'] += 1
                bad['robots']['scout']['stamps']['odom']['sec'] += 1
                receiver.receive(String(data=json.dumps(bad)))
                self.assertEqual(receiver.last_stamp, last)
                wrong = copy.deepcopy(payload); wrong['session_id'] = 'wrong'
                receiver.receive(String(data=json.dumps(wrong)))
                self.assertEqual(receiver.last_stamp, last)
                missing = copy.deepcopy(payload); del missing['robots']['watcher']
                receiver.receive(String(data=json.dumps(missing)))
                for _ in range(5): spin_all()
                self.assertFalse(json.loads(received['watcher']['quality'].data)['valid'])
                listener.unregister()
        finally:
            if relay is not None:
                relay.close()
            for node in reversed(nodes): node.destroy_node()
            local_context.shutdown(); rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
