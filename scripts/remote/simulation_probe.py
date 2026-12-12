"""Bounded end-to-end remote monitor check, including transient-local data."""
import argparse
import json
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException
from rclpy.time import Time


def main():
    p = argparse.ArgumentParser(); p.add_argument('--robots', required=True); a = p.parse_args()
    rclpy.init(); node = rclpy.create_node('remote_simulation_monitor_probe')
    received = set(); subscriptions = []; transforms=Buffer()
    robots=a.robots.split(',')
    requests = [(Clock, '/clock', False), (OccupancyGrid, '/map', True),
                (TFMessage, '/tf', False), (TFMessage, '/tf_static', True)]
    requests += [(String, f'/{r}/robot_description', True) for r in robots]
    for kind, topic, durable in requests:
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE if durable else ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE)
        def receive(message, t=topic):
            received.add(t)
            if isinstance(message,TFMessage):
                update=transforms.set_transform_static if t.endswith('tf_static') else transforms.set_transform
                for transform in message.transforms:update(transform,'remote-monitor')
        subscriptions.append(node.create_subscription(kind, topic, receive, qos))
    deadline = time.monotonic()+90
    expected = {topic for _, topic, _ in requests}
    missing_frames=set(robots)
    while time.monotonic()<deadline and (received != expected or missing_frames):
        rclpy.spin_once(node, timeout_sec=.5)
        for robot in tuple(missing_frames):
            try:transforms.lookup_transform('map',robot+'/base_link',Time())
            except TransformException:continue
            missing_frames.remove(robot)
    print(json.dumps({'received': sorted(received), 'missing': sorted(expected-received),
                      'missing_robot_transforms':sorted(missing_frames)}), flush=True)
    node.destroy_node(); rclpy.shutdown()
    return int(received != expected or bool(missing_frames))


if __name__ == '__main__': raise SystemExit(main())
