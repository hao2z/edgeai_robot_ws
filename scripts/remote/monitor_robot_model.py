#!/usr/bin/env python3
"""Monitor-only robot body for physical sessions.

Physical robots publish no robot_description. This node publishes, on the local
monitor domain only, each robot's chassis/wheel model and the static TF of
those visual links. Sensor frames and base_footprint->base_link stay owned by
the robot, so nothing here competes with its TF tree.
"""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import xacro

URDF = Path(__file__).resolve().parents[2] / 'src/edgeai_robot_description/urdf/edgeai_robot_real.urdf.xacro'
# Provided by the robot itself (hardware static TF and odometry).
ROBOT_FRAMES = {'base_footprint', 'camera_link', 'camera_optical_frame', 'lidar_link', 'imu_link'}


def body_model(robot):
    root = ET.fromstring(xacro.process_file(str(URDF)).toxml())
    root.set('name', robot)
    for link in list(root.findall('link')):
        if link.get('name') in ROBOT_FRAMES:
            root.remove(link)
    joints = []
    for joint in list(root.findall('joint')):
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        if parent in ROBOT_FRAMES or child in ROBOT_FRAMES:
            root.remove(joint)
            continue
        joint.set('type', 'fixed')  # No joint_states on the monitor: wheels at rest pose.
        origin = joint.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        joints.append((robot + '/' + parent, robot + '/' + child, xyz, rpy))
        joint.set('name', robot + '/' + joint.get('name'))
        joint.find('parent').set('link', robot + '/' + parent)
        joint.find('child').set('link', robot + '/' + child)
    for link in root.findall('link'):
        link.set('name', robot + '/' + link.get('name'))
    for gazebo in root.findall('gazebo'):
        root.remove(gazebo)
    return ET.tostring(root, encoding='unicode'), joints


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', required=True, help='Comma-separated robot names')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('monitor_robot_model')
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    broadcaster = StaticTransformBroadcaster(node)
    publishers, transforms = [], []
    for robot in filter(None, args.robots.split(',')):
        description, joints = body_model(robot)
        publisher = node.create_publisher(String, f'/{robot}/robot_description', latched)
        publisher.publish(String(data=description))
        publishers.append(publisher)
        for parent, child, xyz, rpy in joints:
            transform = TransformStamped()
            transform.header.stamp = node.get_clock().now().to_msg()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = xyz
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = quaternion(*rpy)
            transforms.append(transform)
    broadcaster.sendTransform(transforms)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
