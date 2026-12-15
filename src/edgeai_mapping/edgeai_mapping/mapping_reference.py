"""Local startup TF ownership. No task choice or fleet allocation."""
import json
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, StaticTransformBroadcaster, TransformException
from edgeai_runtime.geometry import compose, relative


def pose(p):
    q = p.orientation
    return [p.position.x, p.position.y,
            math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]


class MappingReference:
    def __init__(self, node, config):
        self.node, self.config = node, config
        self.initial = {}
        self.reference = None
        self.saved_initial_count = 0
        self.seeding = config.get('initial_pose_seed', True)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.dynamic = TransformBroadcaster(node)
        self.static = StaticTransformBroadcaster(node)
        self.subscriptions = [node.create_subscription(Odometry, f'/{robot}/odom',
            lambda msg, r=robot: self.initial.setdefault(r, pose(msg.pose.pose)),
            qos_profile_sensor_data) for robot in config['fleet']['localization_robots']]
        self.timer = node.create_timer(.2, self.tick)

    def transform(self, parent, child, p):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.transform.translation.x, msg.transform.translation.y = float(p[0]), float(p[1])
        msg.transform.rotation.z = math.sin(p[2]/2)
        msg.transform.rotation.w = math.cos(p[2]/2)
        return msg

    def tick(self):
        fleet = self.config['fleet']
        primary = fleet['mapping_robots'][0]
        if primary not in self.initial:
            return
        if not self.node.get_clock().now().nanoseconds:
            return
        if self.reference is None:
            try:
                tf = self.buffer.lookup_transform('map', primary+'/odom', Time()).transform
            except TransformException:
                return
            q = tf.rotation
            origin = [tf.translation.x, tf.translation.y,
                      math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
            start = compose(origin, self.initial[primary])
            compass = [start[0], start[1], start[2]-math.pi/2]
            self.reference = dict(mapping_start_pose=start, initial_odoms=self.initial,
                arena_in_map=compass,
                compass_convention='x=east,y=north; primary initial heading=north')
            from pathlib import Path
            target = Path(self.config['directory'])/'mission-reference.json'
            temporary = target.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.reference))
            temporary.replace(target)
            self.saved_initial_count = len(self.initial)
            self.static.sendTransform(self.transform('map', 'arena', compass))
        if self.reference is not None and len(self.initial) != self.saved_initial_count:
            # Late/standby robots must not block origin creation, but their first
            # odometry still belongs to the persisted reference used at handover.
            from pathlib import Path
            target = Path(self.config['directory'])/'mission-reference.json'
            temporary = target.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.reference))
            temporary.replace(target)
            self.saved_initial_count = len(self.initial)
        if not self.seeding:
            return
        for robot in fleet['localization_robots']:
            if robot not in self.initial:
                continue
            from edgeai_runtime.mission_fleet import slam_robots
            if robot in slam_robots(self.config):
                continue
            initial_map = compose(self.reference['mapping_start_pose'],
                                  fleet['robots'][robot]['initial_relative_pose'])
            offset = compose(initial_map, relative(self.initial[robot], [0., 0., 0.]))
            self.dynamic.sendTransform(self.transform('map', robot+'/odom', offset))
