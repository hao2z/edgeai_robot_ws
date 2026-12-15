"""A/B check: upstream RotationShim vs LatestTfRotationShim when TF arrives in gaps.

Reproduces the physical fault without a simulator: map->odom and odom->base are
published at 7 Hz (gaps ~143 ms, longer than upstream's fixed 0.1 s TF wait).
A path straight behind the robot requires an in-place 180 deg turn. The primary
RPP has rotate-to-heading disabled, so any forward speed means the shim gave up.

Run in WSL:  bash scripts/ros/ros-command.sh python3 tests/exploration/shim_latest_tf_check.py [upstream|latest_tf]
Uses ROS_DOMAIN_ID 198 and localhost discovery only.
"""
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

os.environ['ROS_DOMAIN_ID'] = '198'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist  # noqa: E402
from nav2_msgs.action import FollowPath  # noqa: E402
from nav_msgs.msg import Path as PathMsg  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

PARAMS = """
controller_server:
  ros__parameters:
    use_sim_time: false
    controller_frequency: 20.0
    controller_plugins: [FollowPath]
    progress_checker_plugins: [progress_checker]
    goal_checker_plugins: [goal_checker]
    progress_checker: {{plugin: nav2_controller::SimpleProgressChecker,
                        required_movement_radius: 0.0, movement_time_allowance: 100.0}}
    goal_checker: {{plugin: nav2_controller::SimpleGoalChecker, xy_goal_tolerance: 0.05,
                    yaw_goal_tolerance: 0.1}}
    FollowPath:
      plugin: {plugin}
      primary_controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
      angular_dist_threshold: 0.785
      angular_disengage_threshold: 0.5
      forward_sampling_distance: 0.3
      rotate_to_heading_angular_vel: 0.7
      max_angular_accel: 3.0
      simulate_ahead_time: 0.5
      closed_loop: false
      rotate_to_goal_heading: true
      desired_linear_vel: 0.2
      use_rotate_to_heading: false
      use_collision_detection: false
      allow_reversing: false
local_costmap:
  local_costmap:
    ros__parameters:
      use_sim_time: false
      global_frame: odom
      robot_base_frame: base_footprint
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.15
      plugins: [inflation_layer]
      inflation_layer: {{plugin: nav2_costmap_2d::InflationLayer, inflation_radius: 0.2}}
      update_frequency: 5.0
      publish_frequency: 1.0
      transform_tolerance: 0.5
"""


def run(plugin, seconds=8.0):
    with tempfile.TemporaryDirectory() as directory:
        params = Path(directory)/'params.yaml'
        params.write_text(PARAMS.format(plugin=plugin))
        log = Path(directory)/'controller.log'
        with log.open('w') as output:
            server = subprocess.Popen(['ros2', 'run', 'nav2_controller', 'controller_server', '--ros-args',
                                       '--params-file', str(params)], stdout=output, stderr=subprocess.STDOUT)
            manager = subprocess.Popen(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
                                        '-r', '__node:=lifecycle_manager_check', '-p', 'autostart:=true',
                                        '-p', 'node_names:=[controller_server]'],
                                       stdout=output, stderr=subprocess.STDOUT)
        node = rclpy.create_node('shim_tf_check')
        tf = node.create_publisher(TFMessage, '/tf', 100)

        def publish_tf():
            now = node.get_clock().now().to_msg()
            message = TFMessage()
            for parent, child in (('map', 'odom'), ('odom', 'base_footprint')):
                t = TransformStamped()
                t.header.stamp = now
                t.header.frame_id, t.child_frame_id = parent, child
                t.transform.rotation.w = 1.0
                message.transforms.append(t)
            tf.publish(message)
        node.create_timer(1/7., publish_tf)
        commands = []
        node.create_subscription(Twist, '/cmd_vel', lambda m: commands.append((m.linear.x, m.angular.z)), 50)
        client = ActionClient(node, FollowPath, '/follow_path')
        try:
            deadline = time.monotonic()+30
            while not client.wait_for_server(timeout_sec=0.5) or 'Managed nodes are active' not in log.read_text():
                rclpy.spin_once(node, timeout_sec=0.1)
                if time.monotonic() > deadline:
                    raise RuntimeError('controller_server did not activate:\n'+log.read_text()[-3000:])
            goal = FollowPath.Goal()
            goal.controller_id, goal.goal_checker_id = 'FollowPath', 'goal_checker'
            path = PathMsg()
            path.header.frame_id = 'map'
            for i in range(21):  # Straight line behind the robot: (0,0) -> (-1,0).
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose.position.x = -0.05*i
                pose.pose.orientation.z, pose.pose.orientation.w = 1.0, 0.0
                path.poses.append(pose)
            path.header.stamp = node.get_clock().now().to_msg()
            goal.path = path
            future = client.send_goal_async(goal)
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            if future.done() and future.result().accepted:
                future.result().cancel_goal_async()
                for _ in range(20):
                    rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_node()
            for process in (manager, server):
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
        text = log.read_text()
    moving = [c for c in commands if abs(c[0]) > 1e-6 or abs(c[1]) > 1e-6]
    return dict(commands=len(moving),
                forward=sum(1 for v, _ in moving if v > 1e-3),
                rotating=sum(1 for v, w in moving if abs(v) <= 1e-3 and abs(w) > 1e-3),
                log_tail='\n'.join(l for l in text.splitlines() if 'ERROR' in l or 'WARN' in l)[-1500:],
                shim_failures=text.count('Rotation Shim Controller was unable'),
                missed_rate=text.count('Control loop missed its desired rate'),
                extrapolation=text.count('extrapolation into the future'))


if __name__ == '__main__':
    plugins = {'upstream': 'nav2_rotation_shim_controller::RotationShimController',
               'latest_tf': 'edgeai_navigation::LatestTfRotationShim'}
    name = sys.argv[1] if len(sys.argv) > 1 else 'latest_tf'
    rclpy.init()
    try:
        fork = run(plugins[name])
    finally:
        rclpy.shutdown()
    print(name, fork, flush=True)
    if name != 'latest_tf':
        sys.exit(0)
    ok = (fork['commands'] > 120 and fork['missed_rate'] == 0 and fork['forward'] == 0 and fork['shim_failures'] == 0
          and fork['extrapolation'] == 0)
    print('PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)
