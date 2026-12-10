#!/usr/bin/env python3
"""Expand compact fleet telemetry on remote DDS only; never bridge /tf back.

Run: python3 scripts/remote/telemetry_receiver.py --config mission-runtime.json
The transport allowlist must carry /fleet/telemetry only for these sensors.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from submission_records import ROBOT_SNAPSHOT, MAX_SNAPSHOT_AGE_S

# Also works when invoked directly from the synchronized repository.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_mission'))
from edgeai_tasks.fleet_telemetry import (
    TOPIC, MESSAGE_FIELDS, decode_message, fleet_members, localization_settings,
    stamp_dict, stamp_seconds, validate_messages,
)


def selected_rows(payload, session_id, members):
    """Unrecognized sessions are silently ignored, missing robots stay explicit."""
    if payload.get('session_id') != session_id:
        return None
    if payload.get('version') != 1 or not isinstance(payload.get('robots'), dict):
        raise ValueError('Invalid telemetry envelope')
    stamp_seconds(payload['stamp'])
    rows = {}
    for robot, spec in members.items():
        row = payload['robots'].get(robot)
        if row is None:
            rows[robot] = dict(messages={}, quality=dict(valid=False, reason='robot missing from telemetry'))
            continue
        if any(row.get(key) != spec[key] for key in ('namespace', 'base_frame', 'odom_frame')):
            raise ValueError('Telemetry fleet mismatch: '+robot)
        messages = row.get('messages', {})
        if not isinstance(messages, dict) or set(messages)-set(MESSAGE_FIELDS):
            raise ValueError('Unknown telemetry message field')
        if any(row.get('flags', {}).get(name) is not (name in messages) for name in MESSAGE_FIELDS):
            raise ValueError('Telemetry flags disagree with messages')
        for name in messages:
            stamp_seconds(row['stamps'][name])
        rows[robot] = row
    return rows


def _yaw(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError('Invalid pose orientation')
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def submission_robot_rows(decoded, ros_s):
    """Derive estimated planar map poses from the existing validated messages."""
    for robot, samples in decoded.items():
        row = dict(frame_id='map', pose_status='missing', status='unknown')

        def fresh(message):
            stamp = stamp_seconds(stamp_dict(message.header.stamp))
            return stamp > 0 and 0 <= ros_s - stamp <= MAX_SNAPSHOT_AGE_S

        pose = samples.get('localization')
        map_odom, odom_base = (samples.get(key) for key in ('map_odom_tf', 'odom_base_tf'))
        try:
            if pose is not None and fresh(pose):
                position = pose.pose.pose.position
                x, y, yaw = position.x, position.y, _yaw(pose.pose.pose.orientation)
            elif map_odom is not None and odom_base is not None and fresh(map_odom) and fresh(odom_base):
                offset, base = map_odom.transform, odom_base.transform
                angle = _yaw(offset.rotation)
                dx, dy = base.translation.x, base.translation.y
                x = offset.translation.x + math.cos(angle) * dx - math.sin(angle) * dy
                y = offset.translation.y + math.sin(angle) * dx + math.cos(angle) * dy
                heading = angle + _yaw(base.rotation)
                yaw = math.atan2(math.sin(heading), math.cos(heading))
            else:
                if pose is not None or (map_odom is not None and odom_base is not None):
                    row['pose_status'] = 'stale'
                yield robot, row
                continue
            if all(math.isfinite(value) for value in (x, y, yaw)):
                row.update(x=x, y=y, yaw=yaw, pose_status='available')
            else:
                row['pose_status'] = 'invalid'
        except ValueError:
            row['pose_status'] = 'invalid'
        yield robot, row


def create_receiver(config, *, context=None):
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

    class TelemetryReceiver(Node):
        def __init__(self):
            super().__init__('fleet_telemetry_receiver', context=context)
            self.session_id = Path(config['directory']).name
            self.members = fleet_members(config)
            self.types = dict(odom=Odometry, camera=CameraInfo, localization=PoseWithCovarianceStamped,
                              map_odom_tf=TransformStamped, odom_base_tf=TransformStamped, camera_tf=TransformStamped)
            self.publishers_by_robot = {}
            self.tf = TransformBroadcaster(self)
            self.static_tf = StaticTransformBroadcaster(self)
            self.last_stamp = None
            self.submission_path = Path(config['directory']) / ROBOT_SNAPSHOT
            self.last_submission_write = float('-inf')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            pose_topic = 'localization_pose' if localization_settings(config)['backend'] == 'slam' else 'amcl_pose'
            for robot, spec in self.members.items():
                prefix = '/'+spec['namespace']+'/' if spec['namespace'] else '/'
                self.publishers_by_robot[robot] = {
                    name: self.create_publisher(kind, prefix+topic, qos)
                    for name, kind, topic, qos in (
                        ('odom', Odometry, 'odom', qos_profile_sensor_data),
                        ('camera', CameraInfo, 'camera/camera_info', qos_profile_sensor_data),
                        ('localization', PoseWithCovarianceStamped, pose_topic, latched),
                        ('quality', String, 'localization_quality', 1))}
            self.create_subscription(String, TOPIC, self.receive, 1)

        def receive(self, message):
            try:
                payload = json.loads(message.data)
                rows = selected_rows(payload, self.session_id, self.members)
                if rows is None:
                    return
                stamp = stamp_seconds(payload['stamp'])
                # Duplicate/out-of-order packets must not overwrite newer measurements.
                if self.last_stamp is not None and stamp < self.last_stamp:
                    return
                decoded = {}
                qualities = {}
                for robot, row in rows.items():
                    samples = {name: decode_message(data, self.types[name])
                               for name, data in row['messages'].items()}
                    validate_messages(self.members[robot], samples)
                    for name, sample in samples.items():
                        if stamp_dict(sample.header.stamp) != row['stamps'][name]:
                            raise ValueError('Serialized timestamp disagrees with telemetry')
                    decoded[robot] = samples
                    quality = row.get('quality')
                    if quality is None:
                        quality = dict(valid=False, reason='quality missing')
                    if not isinstance(quality, dict):
                        raise ValueError('Invalid quality object')
                    quality = dict(quality, session_id=self.session_id, robot=robot)
                    qualities[robot] = String(data=json.dumps(quality, allow_nan=False))
                self.last_stamp = stamp
            except (ValueError, TypeError, KeyError, AttributeError, RuntimeError) as error:
                self.get_logger().warning('Invalid fleet telemetry: '+str(error), throttle_duration_sec=5.)
                return
            now = time.monotonic()
            if now - self.last_submission_write >= 1.:
                self.last_submission_write = now
                temporary = self.submission_path.with_suffix('.tmp')
                try:
                    data = dict(frame_id='map', monotonic_s=now, ros_s=stamp,
                                robots=dict(submission_robot_rows(decoded, stamp)))
                    temporary.write_text(json.dumps(data, allow_nan=False), encoding='utf-8')
                    temporary.replace(self.submission_path)
                except OSError as error:
                    self.get_logger().warning('Robot snapshot write failed: '+str(error),
                                              throttle_duration_sec=10.)
            for robot, samples in decoded.items():
                pubs = self.publishers_by_robot[robot]
                for name in ('odom', 'camera', 'localization'):
                    if name in samples:
                        pubs[name].publish(samples[name])
                transforms = [samples[name] for name in ('map_odom_tf', 'odom_base_tf', 'camera_tf') if name in samples]
                dynamic = [tf for tf in transforms if stamp_seconds(stamp_dict(tf.header.stamp)) != 0]
                static = [tf for tf in transforms if stamp_seconds(stamp_dict(tf.header.stamp)) == 0]
                if dynamic:
                    self.tf.sendTransform(dynamic)
                if static:
                    self.static_tf.sendTransform(static)
                pubs['quality'].publish(qualities[robot])

    return TelemetryReceiver()


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    args, ros_args = parser.parse_known_args()
    config = json.loads(args.config.read_text())
    rclpy.init(args=ros_args)
    node = create_receiver(config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
