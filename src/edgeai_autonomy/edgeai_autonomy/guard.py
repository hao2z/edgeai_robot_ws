"""The only cmd_vel publisher in the autonomy stack; fail closed on stale input."""
import time
import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, Float64, String
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from .motion_safety import limited_command, swept_check, escape_command, clearance, SAFETY_MARGIN


class Guard(Node):
    STOP_FRONT = 0.29
    STOP_REAR = 0.25
    STOP_HALF_WIDTH = 0.22

    def __init__(self):
        super().__init__('velocity_guard')
        self.stage_budget = self.declare_parameter('stage_budget', 0.).value
        if self.stage_budget:
            self.deadline, self.stage_stopped = None, False
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Float64, 'stage1/start', self.stage_start, qos)
            self.create_subscription(Empty, 'stage1/halt', self.stage_stop, qos)
            self.create_subscription(Empty, 'stage1/end', self.stage_stop, 10)
        self.body_radius = self.declare_parameter('body_radius', 0.).value
        self.real_footprint = tuple(self.declare_parameter('real_footprint', [0., 0., 0., 0.]).value)
        if not any(self.real_footprint):
            self.real_footprint = None
        elif len(self.real_footprint) != 4 or not all(math.isfinite(x) and x > 0. for x in self.real_footprint):
            raise ValueError('Expected positive front, rear, half width and margin')
        self.lidar_pose = self.declare_parameter('lidar_pose', [.10, .08, 0.]).value
        self.max_linear = self.declare_parameter('max_linear', .15).value
        self.max_angular = self.declare_parameter('max_angular', .40).value
        self.odom_stamp = None
        self.measured_velocity = (0., 0.)
        self.competing_publisher = False
        if self.body_radius:
            self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
            self.create_timer(.1, self.check_ownership)
        self.raw = Twist()
        self.command_at = self.scan_at = self.heartbeat_at = 0.0
        self.blocked = False
        self.peer_blocked = False
        self.peer_at = 0.
        self.declare_parameter("require_peer_scan", False)
        self.require_peer_scan = self.get_parameter("require_peer_scan").value
        self.declare_parameter('predictive_guard', False)
        self.predictive_guard = self.get_parameter('predictive_guard').value
        self.lidar_points = np.empty((0, 2))
        self.peer_points = np.empty((0, 2))
        self.scan_valid = False
        self.scan_sim_stamp = None
        self.declare_parameter('check_frequency', 20.)
        frequency=float(self.get_parameter('check_frequency').value)
        if not math.isfinite(frequency) or not 20.<=frequency<=80.:
            raise ValueError('check_frequency must be between 20 and 80 Hz')
        self.create_subscription(LaserScan, "peer_scan", self.peer_scan, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status = self.create_publisher(String, 'autonomy/guard', 10)
        self.detail = self.create_publisher(String, 'autonomy/guard_detail', 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.command, 10)
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Empty, 'autonomy/heartbeat', self.heartbeat, 10)
        # Wall/steady timer keeps stopping commands flowing even if /clock freezes.
        self.create_timer(1./frequency, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def stage_start(self, msg):
        if self.deadline is None and math.isfinite(msg.data) and msg.data >= 0:
            self.deadline = msg.data + self.stage_budget

    def stage_stop(self, _):
        # A late Nav2 command can never re-arm this run.
        self.stage_stopped = True
        self.publisher.publish(Twist())

    def command(self, msg):
        self.raw, self.command_at = msg, time.monotonic()

    def heartbeat(self, msg):
        self.heartbeat_at = time.monotonic()

    def on_odom(self, msg):
        self.odom_stamp = (msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                           if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link' else None)
        v = msg.twist.twist
        self.measured_velocity = (v.linear.x, v.angular.z)

    def check_ownership(self):
        own = (self.get_name(), self.get_namespace())
        self.competing_publisher = any((p.node_name, p.node_namespace) != own
                                       for p in self.get_publishers_info_by_topic('/cmd_vel'))
        if self.competing_publisher:
            self.stage_stop(None)

    def scan(self, msg):
        self.scan_at = time.monotonic()
        self.scan_sim_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min)
        dx, dy, heading = getattr(self, 'lidar_pose', (.10, .08, 0.))
        x = ranges[valid]*np.cos(angles[valid]+heading)+dx
        y = ranges[valid]*np.sin(angles[valid]+heading)+dy
        mask = (x > -self.STOP_REAR) & (x < self.STOP_FRONT) & (np.abs(y) < self.STOP_HALF_WIDTH)
        radius = getattr(self, 'body_radius', 0.)
        if radius:
            mask = clearance(np.c_[x,y], radius=radius, footprint=self.real_footprint) < 0.
        elif getattr(self, 'predictive_guard', False):
            mask = clearance(np.c_[x, y]) < 0.
        self.blocked=bool(mask.any())
        self.blocking_points = np.c_[x[mask], y[mask]][:12].tolist()
        self.lidar_points = np.c_[x, y]
        # An empty/corrupt scan is not evidence of free space. This robot has 360° lidar.
        usable = valid | np.isposinf(ranges)
        self.scan_valid = bool(len(ranges) >= 180 and abs(msg.angle_increment)*len(ranges) >= 6.0
                               and usable.mean() >= .9 and len(x) >= 12)

    def peer_scan(self, msg):
        self.peer_at = time.monotonic()
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
        valid = np.isfinite(ranges)
        x,y = ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid])
        mask = (x > -self.STOP_REAR) & (x < self.STOP_FRONT) & (np.abs(y) < self.STOP_HALF_WIDTH)
        radius = getattr(self, 'body_radius', 0.)
        if radius:
            mask = clearance(np.c_[x,y], radius=radius, footprint=self.real_footprint) < 0.
        elif getattr(self, 'predictive_guard', False):
            mask = clearance(np.c_[x, y]) < 0.
        self.peer_blocked=bool(mask.any())
        self.peer_blocking_points = np.c_[x[mask], y[mask]][:12].tolist()
        self.peer_points = np.c_[x, y]

    def tick(self):
        now = time.monotonic()
        valid = now-self.command_at < 0.7 and now-self.scan_at < 2.0 and now-self.heartbeat_at < 2.0
        valid = valid and math.isfinite(self.raw.linear.x) and math.isfinite(self.raw.angular.z)
        output = Twist()
        reason = 'stale_input'
        valid = valid and (not getattr(self, 'require_peer_scan', False) or now-self.peer_at < .7)
        blocked = self.blocked or getattr(self, 'peer_blocked', False)
        prediction = None
        peer_prediction = None
        predictive = getattr(self, 'predictive_guard', False)
        radius = getattr(self, 'body_radius', 0.)
        footprint = getattr(self, 'real_footprint', None)
        linear = getattr(self, 'max_linear', .15)
        angular = getattr(self, 'max_angular', .4)
        requested = [max(-min(linear,.08), min(linear, self.raw.linear.x)),
                     max(-angular, min(angular, self.raw.angular.z))]
        if radius:
            valid = (valid and self.odom_stamp is not None
                     and -.05 <= self.get_clock().now().nanoseconds/1e9-self.odom_stamp <= .30
                     and not self.competing_publisher)
        if predictive:
            valid = valid and self.scan_valid and now-self.scan_at < .4
            if getattr(self, 'scan_sim_stamp', None) is not None:
                scan_age_sim=self.get_clock().now().nanoseconds/1e9-self.scan_sim_stamp
                valid = valid and -.05 <= scan_age_sim <= .4
            points = np.concatenate((self.lidar_points, self.peer_points))
            # A peer in the requested swept path requires a full stop, even if
            # reducing speed might make the shorter prediction appear clear.
            peer_prediction = swept_check(self.peer_points, *requested)
            if not peer_prediction['safe']:
                prediction = dict(peer_prediction, speed_scale=0.)
                blocked = True
            else:
                requested, prediction = limited_command(points, *requested, radius=radius, footprint=footprint)
                blocked = not prediction['safe']
                if radius and valid:
                    measured = swept_check(points, *self.measured_velocity, radius=radius, footprint=footprint)
                    if not measured['safe']:
                        prediction = dict(measured, speed_scale=0.)
                        blocked = True
        if valid and not blocked:
            output.linear.x, output.angular.z = requested
            reason = ('speed_limited' if predictive and prediction['speed_scale']<1. else
                      'moving_away' if predictive and prediction['reason']=='moving_away' else 'ready')
        elif valid and blocked:
            reason = ('peer_wait' if predictive and peer_prediction is not None and not peer_prediction['safe']
                      else 'predicted_collision' if predictive else 'footprint_obstacle')
        if getattr(self, 'stage_budget', 0.):
            if self.deadline is not None and self.get_clock().now().nanoseconds/1e9 >= self.deadline:
                self.stage_stopped = True
            if self.stage_stopped or self.deadline is None:
                output = Twist()
                reason = 'stage_stopped' if self.stage_stopped else 'waiting_start'
        self.publisher.publish(output)
        self.status.publish(String(data=reason))
        if hasattr(self, 'detail') and (reason != getattr(self, 'last_reason', None)
                                       or now-getattr(self, 'detail_at', 0.) >= 1.):
            gap = float(clearance(points, radius=radius, footprint=footprint).min()) if predictive and len(points) else None
            ages = {name: now-getattr(self, name+'_at') if getattr(self, name+'_at', 0.) else None
                    for name in ('command', 'scan', 'heartbeat', 'peer')}
            self.detail.publish(String(data=json.dumps({
                'reason': reason, 'input_age_wall_seconds': ages,
                'scan_valid': bool(self.scan_valid),
                'lidar_blocked': bool(self.blocked), 'peer_blocked': bool(self.peer_blocked),
                'require_peer_scan': bool(self.require_peer_scan),
                'requested_v_w': [self.raw.linear.x, self.raw.angular.z],
                'applied_v_w': [output.linear.x, output.angular.z],
                'prediction': prediction,
                'peer_prediction': peer_prediction,
                'escape_v_w': escape_command(points) if predictive and valid and blocked and not radius else None,
                'clearance_m': gap,
                'body_clearance_m': gap+(footprint[-1] if footprint else SAFETY_MARGIN) if gap is not None else None,
                'lidar_blocking_points_base': getattr(self, 'blocking_points', []),
                'peer_blocking_points_base': getattr(self, 'peer_blocking_points', [])})))
            self.detail_at, self.last_reason = now, reason


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Guard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
