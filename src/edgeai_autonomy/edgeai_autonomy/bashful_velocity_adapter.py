"""Optional feedback adapter. Launch locally in Bashful's public ROS environment."""
import math
import signal
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robp_interfaces.msg import DutyCycles

from .bashful_velocity_control import DriveLoop


MOTOR_TOPIC = '/phidgets/motor/duty_cycles'


class Adapter(Node):
    def __init__(self):
        super().__init__('zyq_velocity_feedback')
        self.loop = DriveLoop()
        self.command = self.velocity = (0., 0.)
        self.cmd_at = self.odom_at = self.odom_stamp = 0.
        self.last = time.monotonic()
        self.fault = False
        self.motor = None
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(.02, self.tick)

    def on_command(self, msg):
        self.command = (msg.linear.x, msg.angular.z)
        self.cmd_at = time.monotonic()

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            self.odom_at = 0.
            return
        t = msg.header.stamp
        stamp = t.sec + t.nanosec/1e9
        if stamp > self.odom_stamp:
            self.odom_stamp = stamp
            self.odom_at = time.monotonic()
            self.velocity = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def publish(self, left, right):
        msg = DutyCycles()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.duty_cycle_left = left
        msg.duty_cycle_right = right
        self.motor.publish(msg)

    def tick(self):
        now = time.monotonic()
        dt, self.last = now-self.last, now
        if self.motor is None:
            return
        if self.count_publishers(MOTOR_TOPIC) != 1:
            self.fault = True
        sources = self.get_publishers_info_by_topic('/cmd_vel')
        trusted = len(sources) == 1 and sources[0].node_name == 'velocity_guard'
        fresh_odom = (now-self.odom_at < .20
                      and -.05 <= self.get_clock().now().nanoseconds/1e9-self.odom_stamp < .20)
        if self.fault or not trusted or not fresh_odom or now-self.cmd_at > .15:
            self.publish(*self.loop.reset())
            return
        if not all(math.isfinite(x) for x in (*self.velocity, *self.command)):
            self.publish(*self.loop.reset())
            return
        self.publish(*self.loop.step(self.command, self.velocity, dt))


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Adapter()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        until = time.monotonic()+2.
        while time.monotonic() < until and not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
        if stopping:
            return
        if node.count_publishers(MOTOR_TOPIC):
            raise RuntimeError('Motor commands already have an owner')
        if node.count_subscribers(MOTOR_TOPIC) != 1:
            raise RuntimeError('Expected exactly one Phidgets motor subscriber')
        node.motor = node.create_publisher(DutyCycles, MOTOR_TOPIC, 10)
        node.get_logger().info('Feedback adapter ready')
        while not stopping:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        if node.motor is not None:
            for _ in range(4):
                node.publish(0., 0.)
                time.sleep(.025)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
