"""Read-only, bounded-rate records for offline navigation diagnosis."""
import json
import time
from pathlib import Path
import numpy as np
from geometry_msgs.msg import Twist, PolygonStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def feedback_logger(node, directory, label):
    last = [0.]
    def receive(message):
        now = time.monotonic()
        if now-last[0] < 1.:
            return
        last[0] = now
        feedback = message.feedback
        row = {'sim_time': node.get_clock().now().nanoseconds/1e9, 'action': label}
        for field in ('distance_remaining', 'number_of_recoveries', 'angular_distance_traveled'):
            if hasattr(feedback, field):row[field] = getattr(feedback, field)
        with (Path(directory)/'action_feedback.jsonl').open('a') as out:
            out.write(json.dumps(row)+'\n')
    return receive


class RunRecorder:
    def __init__(self, node, directory, namespaces):
        self.node = node
        self.directory = Path(directory) / 'diagnostics'
        self.directory.mkdir()
        self.latest, self.maps, self.scans, self.paths, self.transforms = {}, {}, {}, {}, {}
        self.last_write = 0.
        self.snapshots = 0
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for ns in namespaces:
            prefix = '/' + ns if ns else ''
            for suffix, msg_type, convert in (
                ('cmd_vel_nav', Twist, lambda m: [m.linear.x, m.angular.z]),
                ('cmd_vel', Twist, lambda m: [m.linear.x, m.angular.z]),
                ('autonomy/guard_detail', String, lambda m: json.loads(m.data)),
                ('odom', Odometry, lambda m: {'stamp': stamp(m.header),
                    'xy': [m.pose.pose.position.x, m.pose.pose.position.y],
                    'v_w': [m.twist.twist.linear.x, m.twist.twist.angular.z]}),
                ('amcl_pose', PoseWithCovarianceStamped, lambda m: {'stamp': stamp(m.header),
                    'xy': [m.pose.pose.position.x, m.pose.pose.position.y],
                    'variance_x_y_yaw': [float(m.pose.covariance[i]) for i in (0, 7, 35)]}),
                ('local_costmap/published_footprint', PolygonStamped,
                 lambda m: {'stamp': stamp(m.header), 'frame': m.header.frame_id,
                            'points': [[p.x, p.y] for p in m.polygon.points]})):
                key = prefix + '/' + suffix
                node.create_subscription(msg_type, key,
                    lambda m, k=key, fn=convert: self.record(k, fn(m)), qos_profile_sensor_data)
            for suffix in ('map', 'local_costmap/costmap', 'global_costmap/costmap'):
                key = prefix + '/' + suffix
                node.create_subscription(OccupancyGrid, key,
                    lambda m, k=key: self.maps.update({k: m}), durable)
            key = prefix + '/scan'
            node.create_subscription(LaserScan, key,
                lambda m, k=key: self.scans.update({k: m}), qos_profile_sensor_data)
            key = prefix + '/plan'
            node.create_subscription(NavPath, key,
                lambda m, k=key: self.paths.update({k: m}), qos_profile_sensor_data)
            for suffix in ('tf', 'tf_static'):
                key = prefix + '/' + suffix
                node.create_subscription(TFMessage, key,
                    lambda m, k=key: self.on_tf(k, m), durable if suffix == 'tf_static' else qos_profile_sensor_data)
        for topic in ('/autonomy/events', '/midterm/events'):
            node.create_subscription(String, topic, self.on_event, 10)

    def record(self, key, value):
        self.latest[key] = {'received_wall_monotonic': time.monotonic(), 'value': value}

    def on_tf(self, topic, msg):
        values = self.transforms.setdefault(topic, {})
        for t in msg.transforms:
            p, q = t.transform.translation, t.transform.rotation
            values[t.child_frame_id] = {'parent': t.header.frame_id, 'stamp': stamp(t.header),
                                       'xyz': [p.x, p.y, p.z], 'xyzw': [q.x, q.y, q.z, q.w]}
        if not topic.endswith('tf_static'):
            self.record(topic, {k: v for k, v in values.items() if k in ('odom', 'base_footprint')})

    def on_event(self, msg):
        event = json.loads(msg.data)
        if event['state'] == 'navigation_result' and not event.get('succeeded', False):
            self.snapshot('navigation_failed', event)

    def tick(self, sim_time):
        now = time.monotonic()
        if now - self.last_write < 1.:
            return
        self.last_write = now
        with (self.directory / 'telemetry.jsonl').open('a') as out:
            out.write(json.dumps({'sim_time': sim_time, 'wall_monotonic': now, 'topics': self.latest}) + '\n')

    def snapshot(self, reason, event=None):
        self.snapshots += 1
        root = self.directory / f'snapshot_{self.snapshots:03d}_{reason}'
        root.mkdir()
        metadata = {'reason': reason, 'event': event, 'topics': self.latest,
                    'transforms': self.transforms, 'maps': {}, 'scans': {}, 'plans': {}}
        for key, m in self.maps.items():
            name = key.strip('/').replace('/', '_') + '.npz'
            np.savez_compressed(root / name, data=np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width))
            p, q = m.info.origin.position, m.info.origin.orientation
            metadata['maps'][key] = {'file': name, 'frame': m.header.frame_id, 'stamp': stamp(m.header),
                'resolution': m.info.resolution, 'origin_xyz': [p.x, p.y, p.z], 'origin_xyzw': [q.x, q.y, q.z, q.w]}
        for key, m in self.scans.items():
            name = key.strip('/').replace('/', '_') + '.npz'
            np.savez_compressed(root / name, ranges=np.asarray(m.ranges))
            metadata['scans'][key] = {'file': name, 'frame': m.header.frame_id, 'stamp': stamp(m.header),
                'angle_min': m.angle_min, 'angle_increment': m.angle_increment,
                'range_min': m.range_min, 'range_max': m.range_max}
        for key, m in self.paths.items():
            metadata['plans'][key] = {'frame': m.header.frame_id, 'stamp': stamp(m.header),
                'xy': [[p.pose.position.x, p.pose.position.y] for p in m.poses]}
        (root / 'snapshot.json').write_text(json.dumps(metadata, indent=2))
