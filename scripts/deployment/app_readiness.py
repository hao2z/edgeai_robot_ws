#!/usr/bin/env python3
"""Application-domain readiness of one robot, run on the robot before R1 starts.

Sent over SSH by robot_services.py and executed through ros-command.sh, i.e. in
the same environment and ROS domain as the robot agent. It only subscribes:
no velocity, lifecycle or service request is ever sent.

The hardware check proves drivers publish in the hardware domain; this check
proves the adapter delivered what mapping, navigation and perception consume:
prefixed sensor topics and the complete static/dynamic TF tree.
"""
import json
import sys
import time

TIMEOUT_S = 25.0


def requirements(robot):
    """(kind, name, detail) items the robot profiles depend on."""
    return ([('topic', '/' + robot + '/' + name, None) for name in ('scan', 'odom', 'camera/image')] +
            [('tf', robot + '/' + parent, robot + '/' + child) for parent, child in (
                ('odom', 'base_footprint'), ('base_footprint', 'lidar_link'),
                ('base_footprint', 'camera_optical_frame'))])


def main(robot, timeout=TIMEOUT_S):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, LaserScan

    rclpy.init()
    node = rclpy.create_node('edgeai_app_readiness_' + robot)
    buffer = Buffer()
    TransformListener(buffer, node)
    counts = {}
    kinds = {'scan': LaserScan, 'odom': Odometry, 'camera/image': Image}
    for kind, name, _ in requirements(robot):
        if kind == 'topic':
            message = kinds[name.split('/', 2)[2]]
            counts[name] = 0
            node.create_subscription(message, name, lambda _, n=name: counts.__setitem__(n, counts[n] + 1),
                                     qos_profile_sensor_data)
    transforms = {}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        for kind, parent, child in requirements(robot):
            if kind == 'tf' and not transforms.get(parent + '->' + child):
                try:
                    buffer.lookup_transform(parent, child, Time())
                    transforms[parent + '->' + child] = True
                except TransformException:
                    transforms[parent + '->' + child] = False
        if all(counts.values()) and all(transforms.values()):
            break
    missing = [name for name, count in counts.items() if not count]
    missing += [edge for edge, found in transforms.items() if not found]
    node.destroy_node()
    rclpy.shutdown()
    return dict(ok=not missing, missing=missing, counts=counts, timeout_s=timeout)


if __name__ == '__main__':
    result = main(sys.argv[1])
    print(json.dumps(result), flush=True)
    raise SystemExit(0 if result['ok'] else 1)
