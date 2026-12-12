#!/usr/bin/env python3
"""On-site fixed-setpoint forward/reverse test of the hardware velocity driver.

Default invocation only previews the plan. --execute requires local confirmation.
Does not modify the organizer's hardware driver or velocity adapter.
"""
import argparse
import csv
from datetime import datetime
import getpass
import json
import math
from pathlib import Path
import signal
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='robot2')
    parser.add_argument('--speed', type=float, default=.05, help='Fixed speed setpoint in m/s')
    parser.add_argument('--mode', choices=('translate', 'rotate'), default='translate')
    parser.add_argument('--angular-speed', type=float, default=.15, help='Rotation setpoint in rad/s')
    parser.add_argument('--seconds', type=float, default=3., help='Duration of each moving leg')
    parser.add_argument('--pause', type=float, default=1.5)
    parser.add_argument('--odom-timeout', type=float, default=.5)
    parser.add_argument('--max-rotation-drift', type=float, default=.10, help='Abort rotation if odometry translation exceeds this many metres')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path, help='CSV output path for the locally initiated test runner')
    args = parser.parse_args()
    active = {'speed' if args.mode == 'translate' else 'angular-speed':
              args.speed if args.mode == 'translate' else args.angular_speed,
              'seconds': args.seconds, 'pause': args.pause, 'odom-timeout': args.odom_timeout,
              'max-rotation-drift': args.max_rotation_drift}
    for name, value in active.items():
        if not math.isfinite(value) or value < 0 or (name != 'pause' and value == 0):
            parser.error(f'--{name}={value}: expected a finite ' +
                         ('nonnegative' if name == 'pause' else 'positive') + ' number')
    root = Path(__file__).resolve().parents[2]
    hosts = json.loads((root / 'config/robot_hosts.json').read_text())
    if args.robot not in hosts:
        parser.error('Unknown robot')
    host = hosts[args.robot]
    target_speed = args.speed if args.mode == 'translate' else args.angular_speed
    unit = 'm/s' if args.mode == 'translate' else 'rad/s'
    print(f"{args.robot}={host['name']}; hardware domain={host['domain']}; {args.mode}: "
          f"+{target_speed:.3f} {unit} for {args.seconds:g}s, stop {args.pause:g}s, "
          f"{-target_speed:.3f} {unit} for {args.seconds:g}s, stop.", flush=True)
    if not args.execute:
        print('PREVIEW ONLY. No ROS node or velocity publisher was created.')
        return 0
    username = host['username']
    if (getpass.getuser() != username
            or not (socket.gethostname() == username or socket.gethostname().startswith(username + '-'))):
        parser.error('Execute directly on the selected robot using its assigned account')
    print('Clear the test area, keep the physical stop accessible, and stop other motion controllers.')
    if input(f'Type {username} to start: ').strip() != username:
        print('Canceled.')
        return 0

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init(args=[], domain_id=host['domain'], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('manual_velocity_feedback_test')
    stopped = False
    feedback = None
    received_at = 0.
    driver = {}

    def stop_signal(*_):
        nonlocal stopped
        stopped = True

    old_handlers = {sig: signal.signal(sig, stop_signal) for sig in (signal.SIGINT, signal.SIGTERM)}

    def receive(message):
        nonlocal feedback, received_at
        feedback, received_at = message, time.monotonic()

    subscription = node.create_subscription(Odometry, '/odom', receive, qos_profile_sensor_data)
    def driver_status(message):
        nonlocal driver
        driver = json.loads(message.data)
    driver_subscription = node.create_subscription(
        String, '/' + args.robot + '/hardware/wheel_velocity/status', driver_status, 1)
    publisher = None
    output = args.output or root / 'runtime/motion-tests' / (datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + args.robot + '.csv')
    output.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    try:
        deadline = time.monotonic() + 5
        while (feedback is None or not driver.get('motors_enabled')) and not stopped and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if feedback is None or stopped:
            raise RuntimeError('No initial odometry or test canceled')
        if not driver.get('motors_enabled'):
            raise RuntimeError('The dedicated closed-loop hardware driver is not enabled')
        others = node.get_publishers_info_by_topic('/cmd_vel')
        if others:
            raise RuntimeError('Other /cmd_vel publishers exist: ' + ', '.join(p.node_name for p in others))
        if node.count_subscribers('/cmd_vel') == 0:
            raise RuntimeError('No velocity adapter subscribes to /cmd_vel')
        publisher = node.create_publisher(Twist, '/cmd_vel', 1)
        q = feedback.pose.pose.orientation
        initial_position = feedback.pose.pose.position
        origin = (initial_position.x, initial_position.y)
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        last_phase = ''
        start = time.monotonic()
        next_tick = start
        end = 2 * (args.seconds + args.pause)
        while not stopped:
            now = time.monotonic()
            if now - start >= end:
                break
            rclpy.spin_once(node, timeout_sec=max(0., min(.05, next_tick - now)))
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick = now + .05
            if now - received_at > args.odom_timeout:
                raise RuntimeError('Odometry feedback became stale; stopping')
            elapsed = now - start
            if elapsed < args.seconds:
                phase, target = 'forward', target_speed
            elif elapsed < args.seconds + args.pause:
                phase, target = 'stop', 0.
            elif elapsed < 2 * args.seconds + args.pause:
                phase, target = 'reverse', -target_speed
            else:
                phase, target = 'final_stop', 0.
            if phase != last_phase:
                print(phase, flush=True)
                last_phase = phase
            velocity = feedback.twist.twist.linear.x if args.mode == 'translate' else feedback.twist.twist.angular.z
            q = feedback.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            error_yaw = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
            if not all(math.isfinite(v) for v in (velocity, yaw)):
                raise RuntimeError('Invalid odometry feedback')
            command = Twist()
            if target:
                if args.mode == 'translate' and abs(error_yaw) > math.radians(30):
                    raise RuntimeError('Heading deviated more than 30 degrees; stopping')
                # All feedback control belongs to edgeai_hardware, not this test.
                if args.mode == 'translate':
                    command.linear.x = target
                else:
                    command.angular.z = target
            publisher.publish(command)
            p = feedback.pose.pose.position
            if args.mode == 'rotate' and math.hypot(p.x - origin[0], p.y - origin[1]) > args.max_rotation_drift:
                raise RuntimeError('Unexpected translation during rotation; stopping')
            rows.append((elapsed, phase, target, velocity, command.linear.x, command.angular.z, p.x, p.y, yaw))
        return 1 if stopped else 0
    finally:
        if publisher is not None:
            for _ in range(6):
                publisher.publish(Twist())
                rclpy.spin_once(node, timeout_sec=.05)
        with output.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('elapsed_s', 'phase', 'setpoint_' + unit, 'measured_' + unit, 'command_m_s',
                             'command_rad_s', 'odom_x_m', 'odom_y_m', 'odom_yaw_rad'))
            writer.writerows(rows)
        print('Record: ' + str(output), flush=True)
        for phase in ('forward', 'reverse'):
            samples = [row for row in rows if row[1] == phase]
            if samples:
                mean = sum(row[3] for row in samples) / len(samples)
                print(f'{phase}: measured mean {mean:.3f} {unit}; target {samples[0][2]:.3f} {unit}')
        node.destroy_node()
        rclpy.shutdown()
        for sig, previous in old_handlers.items():
            signal.signal(sig, previous)


if __name__ == '__main__':
    raise SystemExit(main())
