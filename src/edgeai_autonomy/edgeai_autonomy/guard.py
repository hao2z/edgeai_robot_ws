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

    def scan(self, msg):
        self.scan_at = time.monotonic()
        self.scan_sim_stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min)
        # Fixed lidar_link offset in this robot: +0.10 forward, +0.08 left.
        x, y = ranges[valid]*np.cos(angles[valid])+0.10, ranges[valid]*np.sin(angles[valid])+0.08
        mask = (x > -self.STOP_REAR) & (x < self.STOP_FRONT) & (np.abs(y) < self.STOP_HALF_WIDTH)
        if getattr(self,'predictive_guard',False):mask=clearance(np.c_[x,y])<0.
        self.blocked=bool(mask.any())
        self.blocking_points = np.c_[x[mask], y[mask]][:12].tolist()
        self.lidar_points = np.c_[x, y]
        # An empty/corrupt scan is not evidence of free space. This robot has 360° lidar.
        usable = valid | np.isposinf(ranges)
        self.scan_valid = (len(ranges) >= 180 and abs(msg.angle_increment)*len(ranges) >= 6.0
                           and usable.mean() >= .9 and len(x) >= 12)

    def peer_scan(self, msg):
        self.peer_at = time.monotonic()
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
        valid = np.isfinite(ranges)
        x,y = ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid])
        mask = (x > -self.STOP_REAR) & (x < self.STOP_FRONT) & (np.abs(y) < self.STOP_HALF_WIDTH)
        if getattr(self,'predictive_guard',False):mask=clearance(np.c_[x,y])<0.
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
        requested = [max(-.08, min(.15, self.raw.linear.x)), max(-.4, min(.4, self.raw.angular.z))]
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
                prediction = peer_prediction
                prediction = dict(prediction, speed_scale=0.)
                blocked = True
            else:
                requested, prediction = limited_command(points, *requested)
                blocked = not prediction['safe']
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
            ages = {name: now-getattr(self, name+'_at') if getattr(self, name+'_at', 0.) else None
                    for name in ('command', 'scan', 'heartbeat', 'peer')}
            self.detail.publish(String(data=json.dumps({
                'reason': reason, 'input_age_wall_seconds': ages,
                'lidar_blocked': self.blocked, 'peer_blocked': self.peer_blocked,
                'require_peer_scan': self.require_peer_scan,
                'requested_v_w': [self.raw.linear.x, self.raw.angular.z],
                'applied_v_w': [output.linear.x, output.angular.z],
                'prediction': prediction,
                'peer_prediction': peer_prediction,
                'escape_v_w': escape_command(points) if predictive and valid and blocked else None,
                'clearance_m': float(clearance(points).min()) if predictive and len(points) else None,
                'body_clearance_m': float(clearance(points).min()+SAFETY_MARGIN) if predictive and len(points) else None,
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
