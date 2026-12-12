#!/usr/bin/env python3
"""Dedicated robot-local cmd_vel -> encoder PI -> motor duty driver."""
import argparse
import json
from pathlib import Path
import signal
import time

import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from robp_interfaces.msg import Encoders, DutyCycles
from edgeai_drive.velocity import Parameters, WheelVelocity


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', required=True)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--enable-motors', action='store_true', help='Explicitly create a motor command publisher')
    args = parser.parse_args()
    from ament_index_python.packages import get_package_share_directory
    config = args.config or Path(get_package_share_directory('edgeai_hardware')) / 'config/wheel_velocity.yaml'
    parameters = Parameters(**yaml.safe_load(config.read_text()))
    interfaces = Path(get_package_share_directory('edgeai_hardware')) / 'config/hardware_interfaces.yaml'
    profiles = yaml.safe_load(interfaces.read_text())['robots']
    matches = [p for p in profiles.values() if p['namespace'] == args.robot]
    if len(matches) != 1:
        parser.error('Unknown robot namespace')
    rclpy.init(args=[], domain_id=matches[0]['domain_id'], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('wheel_velocity', namespace='/' + args.robot)
    controller = WheelVelocity(parameters)
    motor_topic = '/phidgets/motor/duty_cycles'
    stopping = False
    publisher = None
    started = time.monotonic()
    last_status = ''

    def stop_signal(*_):
        nonlocal stopping
        stopping = True

    handlers = {sig: signal.signal(sig, stop_signal) for sig in (signal.SIGINT, signal.SIGTERM)}

    def command(message):
        controller.receive_command(message.linear.x, message.angular.z, time.monotonic())

    def encoders(message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if abs(time.time() - stamp) > parameters.encoder_timeout_s:
            controller.feedback_time = None
            return
        controller.receive_encoders(message.encoder_left, message.encoder_right, stamp, time.monotonic())

    commands = node.create_subscription(Twist, '/cmd_vel', command, 1)
    feedback = node.create_subscription(Encoders, '/phidgets/motor/encoders', encoders, qos_profile_sensor_data)
    diagnostics = node.create_publisher(String, 'hardware/wheel_velocity/status', 1)

    def control():
        nonlocal publisher, last_status
        now = time.monotonic()
        if args.enable_motors and publisher is None and now - started >= parameters.ownership_settle_s:
            others = node.get_publishers_info_by_topic(motor_topic)
            if others:
                raise RuntimeError('Another motor publisher exists; stop the old adapter before enabling this driver: '
                                   + ', '.join(p.node_name for p in others))
            publisher = node.create_publisher(DutyCycles, motor_topic, 1)
        duty = controller.step(now)
        if publisher is not None:
            message = DutyCycles()
            message.header.stamp = node.get_clock().now().to_msg()
            message.duty_cycle_left, message.duty_cycle_right = duty
            publisher.publish(message)
        if controller.status != last_status:
            node.get_logger().info(controller.status + (' [motors enabled]' if publisher else ' [read-only]'))
            last_status = controller.status

    def report():
        nonlocal publisher
        if publisher is not None:
            others = [p for p in node.get_publishers_info_by_topic(motor_topic)
                      if (p.node_name, p.node_namespace) != (node.get_name(), node.get_namespace())]
            if others:
                node.destroy_publisher(publisher)
                publisher = None
                raise RuntimeError('Motor control ownership changed; aborting the closed-loop driver')
        diagnostics.publish(String(data=json.dumps({'robot': args.robot, 'state': controller.status,
                            'motors_enabled': publisher is not None, 'wheel_setpoint_m_s': controller.setpoint,
                            'wheel_measured_m_s': controller.measured, 'integral_duty': controller.integral})))

    steady = Clock(clock_type=ClockType.STEADY_TIME)
    timer = node.create_timer(1 / parameters.control_rate_hz, control, clock=steady)
    status_timer = node.create_timer(1., report, clock=steady)
    try:
        while not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        timer.cancel()
        status_timer.cancel()
        if publisher is not None:
            for _ in range(6):
                message = DutyCycles()
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        rclpy.shutdown()
        for sig, previous in handlers.items():
            signal.signal(sig, previous)


if __name__ == '__main__':
    main()
