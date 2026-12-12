#!/usr/bin/env python3
"""Bounded, robot-local sensor subscription test; no velocity publisher."""
import collections
import json
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Image, Imu, CameraInfo
from tf2_msgs.msg import TFMessage


def main():
    # The project environment has an application domain; inspect public sensors
    # in the robot's explicit hardware domain regardless of Pixi activation.
    rclpy.init(args=[], domain_id=int(sys.argv[1]))
    node = rclpy.create_node('edgeai_hardware_readonly_probe')
    counts = collections.Counter()
    samples = {}
    transforms = {}

    def receive(topic, msg):
        counts[topic] += 1
        if topic == '/tf_static':
            for transform in msg.transforms:
                transforms[transform.child_frame_id] = transform.header.frame_id
            return
        value = {'frame': msg.header.frame_id}
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        value['age_s'] = round(time.time() - stamp, 3)
        if hasattr(msg, 'child_frame_id'):
            value['child_frame'] = msg.child_frame_id
        if hasattr(msg, 'width'):
            value.update(width=msg.width, height=msg.height)
        if hasattr(msg, 'encoding'):
            value['encoding'] = msg.encoding
        if hasattr(msg, 'ranges'):
            value.update(beams=len(msg.ranges), range_min=msg.range_min, range_max=msg.range_max)
        samples[topic] = value

    specs = [('/odom', Odometry), ('/lidar/scan', LaserScan),
             ('/realsense/color/image_raw', Image), ('/realsense/depth/image_rect_raw', Image),
             ('/realsense/aligned_depth_to_color/image_raw', Image), ('/phidgets/imu/data_raw', Imu),
             ('/realsense/color/camera_info', CameraInfo), ('/realsense/depth/camera_info', CameraInfo)]
    subscriptions = [node.create_subscription(kind, topic, lambda msg, t=topic: receive(t, msg),
                                             qos_profile_sensor_data) for topic, kind in specs]
    subscriptions.append(node.create_subscription(
        TFMessage, '/tf_static', lambda msg: receive('/tf_static', msg),
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    started = time.monotonic()
    try:
        while time.monotonic() - started < 8:
            rclpy.spin_once(node, timeout_sec=.1)
        elapsed = time.monotonic() - started
        missing = [topic for topic, _ in specs if not counts[topic]]
        print(json.dumps({'duration_s': elapsed, 'counts': dict(counts), 'samples': samples,
                          'observed_hz': {topic: round(count / elapsed, 2) for topic, count in counts.items()},
                          'static_tf': transforms, 'missing': missing}), flush=True)
        return int(bool(missing))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
