#!/usr/bin/env python3
"""Fan out localized scans between robot bridges in the R1 ROS domain."""
import argparse
from functools import partial
import json
from pathlib import Path
import sys

from mission_routes import SCAN_DOWNLINK, SCAN_UPLINK, fleet_names


def wire_scan_router(node, robots):
    from edgeai_mapping_msgs.msg import LocalizedLaserScan

    # R1 explicitly replays the most recent source sample; no bridge durability
    # discovery race can strand a stationary late-starting mapper.
    publishers = {robot: node.create_publisher(LocalizedLaserScan, f'/{robot}/{SCAN_DOWNLINK}', 50)
                  for robot in robots}
    latest = {}

    def forward(source, message):
        latest[source] = message
        for robot, publisher in publishers.items():
            if robot != source:
                publisher.publish(message)

    for robot in robots:
        node.create_subscription(LocalizedLaserScan, f'/{robot}/{SCAN_UPLINK}',
                                 partial(forward, robot), 50)

    def replay():
        for source, message in latest.items():
            for robot, publisher in publishers.items():
                if robot != source:
                    publisher.publish(message)
    node.create_timer(1., replay)


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True, help='Prepared mission-runtime.json')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        robots = fleet_names(json.loads(args.config.read_text(encoding='utf-8')))
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))

    rclpy.init()
    try:
        node = rclpy.create_node('slam_scan_router')
        try:
            wire_scan_router(node, robots)
            node.get_logger().info('Routing localized scans for: ' + ', '.join(robots))
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
