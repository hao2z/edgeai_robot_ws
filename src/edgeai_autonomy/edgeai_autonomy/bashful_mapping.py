"""Bashful supervised autonomous mapping from the live SLAM map."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import Spin
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float64
from sensor_msgs.msg import CompressedImage
import yaml

from .field_profile import BODY_M, CENTER_X, FIELD_LINEAR_MAX_MPS, field_footprint, standby_in_map, validate_profile
from .geometry import coverage_goals, yaw
from .mission import Mission
from .motion_safety import AXLE_X, FRONT, HALF_WIDTH, REAR
from .stage1 import StageEnded, stamp


# Axle-centred padded envelope. Check that the entire robot fits before driving.
RADIUS = .39
# Confirmed from physical robot + tf_camera (x=+0.09 m) + tf_lidar (x=0.0 m):
# drive axle is near the front (+x, ~12.75 cm to front bumper), while the NUC
# and caster wheels extend ~31.25 cm behind the axle (-x).
BASHFUL_BODY_M = BODY_M
LIDAR_POSE = [0., .09, 0.]
SERVERS = [
    ('nav2_controller', 'controller_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def planner_radius(footprint):
    if footprint is None:
        return RADIUS
    half, margin = max(footprint[2:-1]), footprint[-1]
    # Global paths need straight-through clearance. The local footprint and
    # swept-laser guard account for the longer fore/aft envelope during turns.
    return half+margin


def configure_nav(path, turn_speed, footprint=None, linear_speed=.25):
    cfg = yaml.safe_load(path.read_text())
    linear_speed = min(linear_speed, FIELD_LINEAR_MAX_MPS)
    radius = planner_radius(footprint)
    for _, name in SERVERS:
        p = cfg[name]['ros__parameters']
        p['use_sim_time'] = False
        p['enable_stamped_cmd_vel'] = False
        if 'robot_base_frame' in p:
            p['robot_base_frame'] = 'base_link'
    for name in ('local_costmap', 'global_costmap'):
        p = cfg[name][name]['ros__parameters']
        p.update(use_sim_time=False, robot_base_frame='base_link',
                 footprint='', footprint_padding=0., robot_radius=radius)
        if footprint and name == 'local_costmap':
            front, rear, left = footprint[:3]
            right, margin = footprint[-2:]
            p.update(footprint=json.dumps([[front, left], [front, -right],
                                          [-rear, -right], [-rear, left]]), footprint_padding=margin)
        layer = 'voxel_layer' if name == 'local_costmap' else 'obstacle_layer'
        p[layer]['scan']['topic'] = '/lidar/scan_filtered'
        p[layer]['scan']['inf_is_valid'] = True
    cfg['controller_server']['ros__parameters']['FollowPath'].update(
        desired_linear_vel=linear_speed, lookahead_dist=.35, rotate_to_heading_angular_vel=turn_speed,
        max_angular_accel=5.0,
        min_approach_linear_velocity=min(.12, linear_speed), regulated_linear_scaling_min_speed=min(.12, linear_speed))
    cfg['controller_server']['ros__parameters']['general_goal_checker'].update(
        xy_goal_tolerance=.20, yaw_goal_tolerance=3.14)
    cfg['behavior_server']['ros__parameters']['max_rotational_vel'] = turn_speed
    cfg['velocity_guard'] = {'ros__parameters': dict(
        use_sim_time=False, predictive_guard=True, filter_thin_obstacles=True,
        body_radius=radius, lidar_pose=LIDAR_POSE,
        max_linear=linear_speed, max_angular=turn_speed)}
    if footprint:
        cfg['velocity_guard']['ros__parameters']['real_footprint'] = list(footprint)
    cfg['lifecycle_manager'] = {'ros__parameters': dict(
        use_sim_time=False, autostart=True, node_names=[n for _, n in SERVERS])}
    return cfg


def verify_lidar_mount(node):
    transform = node.tf.lookup_transform('base_link', 'lidar_link', Time()).transform

    pose = [transform.translation.x, transform.translation.y, yaw(transform.rotation)]
    q = transform.rotation
    if math.dist(pose, LIDAR_POSE) > .015 or abs(q.x) > .01 or abs(q.y) > .01:
        raise RuntimeError(f'Unexpected lidar mount transform {pose}')
    return pose


class BashfulMission(Mission):
    def start_rgb_capture(self, limit):
        self.rgb_limit = limit
        self.rgb_count = 0
        self.last_rgb = None
        self.rgb_dir = self.output/'camera'
        self.rgb_dir.mkdir()
        self.create_subscription(CompressedImage, '/realsense/color/image_raw/compressed',
                                 self.capture_rgb, qos_profile_sensor_data)

    def capture_rgb(self, msg):
        if self.rgb_count >= self.rgb_limit or not self.stage.receiving():
            return
        if self.config.get('survey_only'):
            if self.odom is None or self.now()-stamp(self.odom) > .25:
                return
            velocity = self.odom.twist.twist
            if abs(velocity.linear.x) >= .02 or abs(velocity.angular.z) >= .03:
                return
        captured_at = stamp(msg)
        elapsed = captured_at-self.stage.clock.start
        if elapsed < 0 or not 0 <= self.now()-captured_at <= 1.:
            return
        pose = self.position()
        if pose is None:
            return
        if self.last_rgb:
            previous_s, previous_pose = self.last_rgb
            moved = (math.dist(pose[:2], previous_pose[:2]) >= .18
                     or abs(math.remainder(pose[2]-previous_pose[2], math.tau)) >= .24)
            if elapsed-previous_s < 2. or not moved:
                return
        data = bytes(msg.data)
        if data.startswith(b'\xff\xd8'):
            extension = 'jpg'
        elif data.startswith(b'\x89PNG\r\n\x1a\n'):
            extension = 'png'
        else:
            return
        name = f'{self.rgb_count+1:02d}.{extension}'
        (self.rgb_dir/name).write_bytes(data)
        with (self.rgb_dir/'frames.jsonl').open('a') as log:
            log.write(json.dumps(dict(file=name, stage_s=elapsed, stamp_s=captured_at,
                                      map_pose=list(pose), pose_stamp_s=self.pose_stamp,
                                      frame=msg.header.frame_id))+'\n')
        self.rgb_count += 1
        self.last_rgb = elapsed, pose

    def on_guard(self, msg):
        super().on_guard(msg)
        if self.action_name is not None and self.stage.receiving():
            fields = ('reason', 'requested_v_w', 'applied_v_w', 'clearance_m', 'input_age_wall_seconds',
                      'lidar_blocking_points_base')
            sample = {key: self.guard_detail.get(key) for key in fields}
            with (self.output/'guard_samples.jsonl').open('a') as log:
                log.write(json.dumps(dict(stage_s=self.stage.clock.elapsed(), **sample))+'\n')

    def on_grid(self, msg):
        # Before arming, this is a readiness sample only. Discard it at start.
        if self.stage.clock.start is None:
            self.grid = msg
        else:
            super().on_grid(msg)

    def verify_hardware(self, *, require_clear):
        def readiness():
            odom = self.odom
            return dict(
                map_fresh=self.grid is not None and 0 <= self.now()-stamp(self.grid) < 8.,
                map_pose=self.position() is not None,
                odom_fresh=odom is not None and -.05 <= self.now()-stamp(odom) <= .25,
                odom_frames=odom is not None and (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base_link'),
                stationary=odom is not None and abs(odom.twist.twist.linear.x) < .02
                    and abs(odom.twist.twist.angular.z) < .03,
                guard_fresh=time.monotonic()-self.guard_received < 1.5,
                guard_locked=self.guard_detail.get('reason') == 'waiting_start',
                scan_valid=self.guard_detail.get('scan_valid') is True,
                scan_clear=not require_clear or (self.guard_detail.get('clearance_m') or 0.) > 0.,
                exclusive_velocity=self.count_publishers('/cmd_vel') == 1
                    and self.count_subscribers('/cmd_vel') == 1)
        try:
            self.wait(lambda: all(readiness().values()), 15., 'mapping preflight')
        except RuntimeError as error:
            failed = [name for name, passed in readiness().items() if not passed]
            raise RuntimeError(f'{error}. Failed checks: {failed}. Guard: {self.guard_detail}') from error
        pose = verify_lidar_mount(self)
        self.transition('hardware_ready', lidar_pose=pose, guard=self.guard_detail)

    def wait_for_navigation(self):
        # main() verifies all lifecycle states and the real robot while motion is still locked.
        if self.config.get('field_starts'):
            pose = self.position()
            if pose is None:
                raise RuntimeError('No fresh SLAM anchor')
            self.stage.standby_poses = standby_in_map(self.config['field_starts'], pose)
            self.config['parked_poses'] = self.stage.standby_poses
            self.transition('field_anchor', axle=list(pose), standby=self.stage.standby_poses)
        self.grid = None
        now = self.now()
        self.stage.ready = True
        self.stage.clock.begin(now)
        self.start_pub.publish(Float64(data=now))
        self.wait(lambda: self.grid is not None, 12., 'new SLAM map after start')
        if self.config.get('survey_only'):
            self.panorama()
            raise StageEnded('referee_stop')
        if self.config.get('calibrate_drive'):
            self.calibrate_drive()
            raise StageEnded('referee_stop')
        if self.config.get('drive_check'):
            self.check_drive()
            raise StageEnded('referee_stop')
        # Collect intersecting scans before deciding whether sparse first-scan
        # unknown cells separate the initial pose from reachable free space.
        goal = Spin.Goal()
        goal.target_yaw = math.pi/3
        goal.time_allowance = Duration(seconds=14).to_msg()
        start_yaw = yaw(self.odom.pose.pose.orientation)
        self.transition('initial_lidar_survey', radians=goal.target_yaw)
        surveyed = self.action(self.spin_action, goal, timeout_sim=16.)
        turned = abs(math.remainder(yaw(self.odom.pose.pose.orientation)-start_yaw, math.tau))
        usable_survey = surveyed or turned >= math.pi/4
        self.transition('initial_lidar_survey_result', succeeded=surveyed, usable_survey=usable_survey,
                        encoder_yaw_change_rad=turned, action_result=self.last_action_result)
        if not usable_survey and not self.config.get('real_footprint'):
            raise RuntimeError('Initial lidar survey could not turn. Check guard samples and motor response.')
        previous = stamp(self.grid)
        self.wait(lambda: stamp(self.grid) > previous, 8., 'updated map after lidar survey')
        if self.config.get('real_footprint'):
            # Recovery interprets stale command input as an unsafe condition.
            # Seed a fresh zero command before the bounded recovery check.
            self.stop.publish(Twist())
            paused = time.monotonic()+.2
            while time.monotonic()<paused:
                self.tick()
            self.recover_planning_clearance()

    def panorama(self):
        accumulated = 0.
        for index in range(6):
            goal = Spin.Goal()
            goal.target_yaw = min(math.pi/2, (math.tau-accumulated)/(6-index))
            goal.time_allowance = Duration(seconds=15).to_msg()
            start = yaw(self.odom.pose.pose.orientation)
            before = self.rgb_count
            ok = self.action(self.spin_action, goal, timeout_sim=17.)
            def still_image():
                odom = self.odom
                v = odom.twist.twist
                return (0 <= self.now()-stamp(odom) < .25 and abs(v.linear.x) < .02
                        and abs(v.angular.z) < .03
                        and (self.rgb_count > before or self.rgb_count >= self.rgb_limit))
            # The camera callback also enforces a fresh frame and distinct view.
            self.wait(still_image, 5., 'stopped with camera frame')
            turned = math.remainder(yaw(self.odom.pose.pose.orientation)-start, math.tau)
            accumulated += turned
            self.transition('panorama_step', index=index+1, turned_rad=turned,
                            cumulative_rad=accumulated, nav_succeeded=ok, frames=self.rgb_count)
            if turned < max(.15, goal.target_yaw-.25):
                raise RuntimeError('Panorama did not reach the next viewpoint')
        if abs(accumulated-math.tau) > .20:
            raise RuntimeError(f'Panorama stopped after {math.degrees(accumulated):.1f} degrees')
        self.transition('panorama_finished', cumulative_rad=accumulated, frames=self.rgb_count)

    def check_drive(self):
        # Commissioning pulse. Same laser, ownership and timeout checks as Nav2.
        if self.guard_detail.get('clearance_m', 0.) < .12:
            raise RuntimeError('Drive check requires 0.12 m outside the padded footprint')
        initial = self.odom.pose.pose.position
        until = time.monotonic()+.8
        command = Twist()
        command.linear.x = .09
        self.action_name = 'drive_check'
        try:
            while time.monotonic() < until:
                self.stop.publish(command)
                self.tick()
        finally:
            self.stop.publish(Twist())
        final = self.odom.pose.pose.position
        self.transition('drive_check_result', encoder_translation_m=math.hypot(
            final.x-initial.x, final.y-initial.y))
        self.stage.end('referee_stop')

    def calibrate_drive(self):
        rows = []
        commands = {'straight': (.10, 0.), 'spin': (0., .50)}
        mode = self.config['calibrate_drive']
        for name in (commands if mode == 'both' else [mode]):
            linear, angular = commands[name]
            if self.guard_detail.get('clearance_m', 0.) < .12:
                raise RuntimeError(f'Insufficient laser clearance for {name} calibration')
            initial = self.odom
            t0 = self.now()
            command = Twist()
            command.linear.x, command.angular.z = linear, angular
            self.action_name = name
            last = stamp(initial)
            try:
                while self.now()-t0 < 1.5:
                    self.stop.publish(command)
                    self.tick()
                    odom = self.odom
                    t = stamp(odom)
                    if t > last and t <= self.now() and t >= t0:
                        v = odom.twist.twist
                        rows.append(dict(test=name, time_s=t-t0, v_mps=v.linear.x, w_radps=v.angular.z))
                        last = t
            finally:
                self.stop.publish(Twist())
                (self.output/'calibration.json').write_text(json.dumps(rows, indent=2)+'\n')
            began = time.monotonic()
            still = None
            self.action_name = name+'_stop'
            while time.monotonic()-began < 4.:
                self.stop.publish(Twist())
                self.tick()
                odom = self.odom
                v = odom.twist.twist
                t = stamp(odom)
                if 0 <= self.now()-t < .25 and abs(v.linear.x) < .02 and abs(v.angular.z) < .03:
                    still = t if still is None else still
                    if t-still >= .5:
                        break
                else:
                    still = None
            else:
                raise RuntimeError(f'Could not confirm {name} stopped')
            p0, p1 = initial.pose.pose, odom.pose.pose
            self.transition('calibration_result', test=name, requested=[linear, angular],
                            displacement_m=math.hypot(p1.position.x-p0.position.x, p1.position.y-p0.position.y),
                            yaw_delta_rad=math.remainder(yaw(p1.orientation)-yaw(p0.orientation),math.tau))

    def scan(self, radians=2*math.pi, required=True):
        if self.config.get('detect_markers'):
            ok = super().scan(radians=radians, required=required)
            pose = self.position()
            if not ok and pose is not None and self.guard_detail.get('scan_valid'):
                self.surveyed_axle.append(pose[:2])
                self.surveyed.append(pose[:2])
            return ok
        # A full lidar rotation is already received each laser scan.
        pose = self.position()
        if pose is not None and self.guard_detail.get('scan_valid'):
            self.surveyed_axle.append(pose[:2])
            self.surveyed.append(pose[:2])
            return True
        return False

    def select_exploration_goal(self, inputs, hints, options, exhaustive, pending_surface):
        if (self.config.get('console_telemetry') and self.config.get('expected_target_count')
                and len({t['id'] for t in self.targets}) >= self.config['expected_target_count']):
            hints, pending_surface = [], None
        goals, purpose, pending = super().select_exploration_goal(
            inputs, hints, options, exhaustive, pending_surface)
        min_targets = int(self.config.get('expected_target_count', 0))
        skip_surface = bool(self.config.get('skip_surface_observation', False)) and (
            min_targets <= 0 or len(self.targets) >= min_targets)
        if not goals and not skip_surface:
            # Small practice arenas can have no candidate at the simulator's
            # 45–60 cm thresholds even though a shorter observation leg is feasible.
            options = {**options, 'segment_length': min(.45, options['segment_length'])}
            goals = coverage_goals(*inputs, **options, visited_radius=.30, allow_stationary=True)
            goals = [g for g in goals if math.dist((g['x'], g['y']), inputs[3][:2]) >= .18
                     and all(math.dist((g['x'], g['y']), previous) >= .28 for previous in inputs[4])]
            if goals:
                return goals, 'surface_observation', None
        return goals, purpose, pending

    def recover_planning_clearance(self):
        # Use the measured shape to distinguish planner inflation from a
        # physical obstacle. Every step still passes through the live guard.
        return bool(self.config.get('real_footprint')) and super().recover_planning_clearance()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config-dir', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--budget', type=float, default=360.)
    parser.add_argument('--body-m', nargs=3, type=float, default=BASHFUL_BODY_M, metavar=('FRONT', 'REAR', 'WIDTH'),
                        help='Measured distances from axle, and full width in metres')
    parser.add_argument('--rgb-samples', type=int, default=0, choices=range(16),
                        metavar='COUNT', help='Save up to 15 RGB frames at distinct viewpoints')
    parser.add_argument('--survey-only', action='store_true', help='Turn in place and save six stopped views')
    parser.add_argument('--verify-only', action='store_true')
    parser.add_argument('--calibrate-drive', nargs='?', const='both', choices=['both', 'straight', 'spin'],
                        help='Supervised 1.5 s calibration pulses')
    parser.add_argument('--drive-check', action='store_true', help='One supervised 0.8 s motion check')
    parser.add_argument('--turn-speed', type=float, default=.28,
                        help='Guard and Nav2 angular speed limit in rad/s')
    parser.add_argument('--start-slam', action='store_true', help='Start a fresh SLAM session')
    parser.add_argument('--detect-markers', action='store_true', help='Run live ArUco perception node')
    parser.add_argument('--expected-targets', type=int, default=2,
                        help='Stop surface sweep once this many ArUco targets are confirmed (0=skip sweep)')
    parser.add_argument('--robot-id', default='robot_1', choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'),
                        help='Fleet robot ID of this exploring robot')
    parser.add_argument('--standby-poses', default=None,
                        help='JSON string or YAML/JSON file mapping standby robot IDs to [x, y, yaw] in map frame')
    parser.add_argument('--edge-url', default=None,
                        help='Optional R1 Edge Coordinator URL (e.g. http://127.0.0.1:18995) to upload frozen Stage 1 bundle')
    parser.add_argument('--field-profile', type=Path)
    args = parser.parse_args()
    profile = validate_profile(json.loads(args.field_profile.read_text())) if args.field_profile else None
    linear_speed = FIELD_LINEAR_MAX_MPS
    if profile:
        linear_speed, args.turn_speed = profile['mapping']
    if args.survey_only and not args.rgb_samples:
        args.rgb_samples = 12
    if not math.isfinite(args.budget) or args.budget < 10:
        parser.error('Budget must be at least 10 seconds')
    if not .12 <= args.turn_speed <= .90:
        parser.error('Turn speed must be between 0.12 and 0.90 rad/s')
    if args.body_m and not all(math.isfinite(x) and .08 <= x <= 1. for x in args.body_m):
        parser.error('Invalid measured body dimensions')
    footprint = None if args.body_m is None else field_footprint(args.body_m)
    radius = planner_radius(footprint)
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    standby_poses = {}
    if args.standby_poses:
        sp_path = Path(args.standby_poses)
        standby_poses = (yaml.safe_load(sp_path.read_text()) if sp_path.is_file()
                         else json.loads(args.standby_poses))
        if not isinstance(standby_poses, dict):
            parser.error('--standby-poses must decode to a robot_id -> [x, y, yaw] mapping')
    mission_config = yaml.safe_load((args.config_dir/'task1.yaml').read_text())
    mission_config.update(stage1=True, survey_only=args.survey_only, drive_check=args.drive_check, calibrate_drive=args.calibrate_drive, base_frame='base_link', axle_offset_m=0.,
                          robot_id=args.robot_id, standby_robot_poses=standby_poses,
                          detect_markers=args.detect_markers,
                          normal_marker_ids=[1, 8], cooperative_marker_ids=[2, 10],
                          optical_frame='realsense_camera_color_optical_frame',
                          accept_any_marker_id=True, save_debug_camera=False,
                          min_observations=2, max_reprojection_error_px=3.0, min_confirm_side_px=16.0,
                          expected_target_count=args.expected_targets if args.detect_markers else 0,
                          require_survey_camera_progress=False, camera_aware_observation=False,
                          global_planner_radius_m=radius, exploration_clearance_m=radius,
                          observation_clearance_m=radius+.05, surface_viewpoint_clearance_m=radius+.05,
                          turn_staging_clearance_m=radius+.05,
                          surface_visibility_range_m=2.0, surface_dedup_radius_m=.90, min_surface_gain=8,
                          real_footprint=list(footprint) if footprint else None,
                          navigation_segment_length_m=2.0, navigation_timeout_sim_seconds=25.,
                          nav_stall_sim_seconds=5., failed_goal_cooldown_sim_seconds=18.,
                          max_consecutive_navigation_failures=0,
                          min_frontier_cells=8, frontier_distance_power=2.0, frontier_heading_weight=0.5,
                          skip_surface_observation=True,
                          skip_frontier_transit_scan=True,
                          min_frontier_scan_spacing_m=1.8 if args.detect_markers else 2.5,
                          mission_timeout_sim_seconds=args.budget)
    if profile:
        mission_config.update(**(dict(field_starts=profile['starts']) if profile.get('starts') else {}), center_offset_x=CENTER_X,
                              console_telemetry=True, normal_marker_ids=profile['normal'],
                              cooperative_marker_ids=profile['coop'], accept_any_marker_id=False,
                              marker_dictionary=profile['dictionary'], marker_size_m=profile['size'],
                              expected_target_count=profile['target_count'])
    mission_yaml = args.output/'mission.yaml'
    mission_yaml.write_text(yaml.safe_dump(mission_config))
    nav_yaml = args.output/'navigation.yaml'
    cfg = configure_nav(args.config_dir/'nav2.yaml', args.turn_speed, footprint, linear_speed)
    guard = cfg['velocity_guard']['ros__parameters']
    guard['stage_budget'] = args.budget
    if args.calibrate_drive:
        guard.update(max_linear=.10, max_angular=.50)
    nav_yaml.write_text(yaml.safe_dump(cfg))
    children = []

    def launch(name, command, remaps=()):
        with (args.output/(name+'.log')).open('wb') as log:
            children.append(subprocess.Popen(
                [*command, '--ros-args', '--params-file', str(nav_yaml), *remaps],
                stdout=log, stderr=subprocess.STDOUT))

    def executable(pkg, name):
        return str(Path(get_package_prefix(pkg))/'lib'/pkg/name)

    rclpy.init(args=['--ros-args', '-p', 'simulation:=false', '-p', f'config:={mission_yaml}',
                     '-p', f'output:={args.output}'], signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = None
    try:
        # Preserve any existing physical driver/SLAM sessions. This command owns only navigation.
        node = BashfulMission()
        if args.rgb_samples:
            node.start_rgb_capture(args.rgb_samples)
        # Allow DDS discovery before checking whether the shared robot is idle.
        until = time.monotonic()+1.
        while time.monotonic() < until:
            node.tick()
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('A /cmd_vel publisher is already active')
        launch('guard', [sys.executable, '-c', 'from edgeai_autonomy.guard import main; main()'],
               ('-r', 'scan:=/lidar/scan', '-r', 'scan_filtered:=/lidar/scan_filtered'))
        if args.detect_markers:
            with (args.output/'detector.log').open('wb') as log:
                children.append(subprocess.Popen(
                    [sys.executable, '-c', 'from edgeai_autonomy.detector import main; main()',
                     '--ros-args', '-p', 'simulation:=false', '-p', f'config:={mission_yaml}',
                     '-p', f'output:={args.output}',
                     '-r', '/camera/image:=/realsense/color/image_raw',
                     '-r', '/camera/camera_info:=/realsense/color/camera_info'],
                    stdout=log, stderr=subprocess.STDOUT))
        if args.start_slam:
            if node.count_publishers('/map'):
                raise RuntimeError('Stop the previous map publisher before starting fresh SLAM')
            config = (Path(get_package_prefix('slam_toolbox'))/'share/slam_toolbox/config'
                      /'mapper_params_online_async.yaml')
            slam = yaml.safe_load(config.read_text())
            slam['slam_toolbox']['ros__parameters'].update(
                use_sim_time=False, scan_topic='/lidar/scan_filtered', base_frame='base_link',
                min_pass_through=1, map_update_interval=1., minimum_travel_distance=.08, minimum_travel_heading=.12)
            slam_yaml = args.output/'slam.yaml'
            slam_yaml.write_text(yaml.safe_dump(slam))
            with (args.output/'slam.log').open('wb') as log:
                children.append(subprocess.Popen(
                    ['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                     'use_sim_time:=false', f'slam_params_file:={slam_yaml}'],
                    stdout=log, stderr=subprocess.STDOUT))
        node.verify_hardware(require_clear=not args.verify_only)
        for pkg, name in SERVERS:
            launch(name, [executable(pkg, name)], ('-r', 'cmd_vel:=cmd_vel_nav'))
        pkg = 'nav2_lifecycle_manager'
        launch('lifecycle_manager', [executable(pkg, 'lifecycle_manager')], ('-r', '__node:=lifecycle_manager'))
        previous_tick = node.tick

        def check_children():
            previous_tick()
            if profile:
                control = json.loads((args.field_profile.parent/'control.json').read_text())
                if control['stop'] or time.monotonic()-control['stamp'] > 2.5:
                    node.stage.end('referee_stop')
                    raise StageEnded('referee_stop')
            dead = [child for child in children if child.poll() is not None]
            if dead:
                raise RuntimeError(f'Navigation process exited ({dead[0].returncode}). See logs.')

        node.tick = check_children
        Mission.wait_for_navigation(node)
        node.verify_hardware(require_clear=not args.verify_only)
        if args.verify_only:
            print('Mapping preflight passed. Wheels remained locked.', flush=True)
            return
        node.start_pub = node.create_publisher(Float64, '/stage1/start',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: node.stage.end('referee_stop'))
        ok = node.run()
        if args.edge_url and (args.output / 'handover.json').is_file():
            from .edge_io import http_json, pack_stage1_bundle
            payload = pack_stage1_bundle(args.output, standby_poses=standby_poses)
            resp = http_json(args.edge_url.rstrip('/') + '/stage1/upload', payload)
            (args.output / 'edge_stage1_sync.json').write_text(json.dumps(resp, indent=2) + '\n')
        raise SystemExit(0 if ok else 1)
    finally:
        # Shut down navigation before the last zero-velocity publisher.
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT if child is not children[0] else signal.SIGTERM)
                try:
                    child.wait(timeout=4.)
                except subprocess.TimeoutExpired:
                    child.terminate()
                    try:
                        child.wait(timeout=2.)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
