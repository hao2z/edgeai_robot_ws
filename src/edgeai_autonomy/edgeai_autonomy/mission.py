"""SLAM-driven frontier exploration -> frozen target list -> normal rescue."""
from collections import deque
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CameraInfo
from nav2_msgs.action import NavigateToPose, Spin
from lifecycle_msgs.srv import GetState
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener, TransformException
import yaml
from .drive_odometry import AXLE_OFFSET_X
from .motion_safety import HALF_WIDTH, SAFETY_MARGIN
from .geometry import planning_position
from .breadcrumb_recovery import reverse_route, recovery_twist
from .diagnostics import feedback_logger
from .geometry import planning_escape, prefer_turn_space, committed_goal, frontier_goals, observation_goals, coverage_goals, clearance_at, rescue_goal, yaw, matrix, mask_peers
from .task1_artifacts import export_handover
from .stage1 import StageOne, StageEnded, stamp
from .viewpoints import camera_observation_goals, marker_framing


def catalogue_complete(node):
    ids = node.config.get('practice_catalogue')
    return bool(ids) and set(ids).issubset(t['id'] for t in node.targets) and not fresh_hints(node)


def fresh_hints(node):
    confirmed = {t['id'] for t in node.targets}
    return [h for h in node.hints if h['id'] not in confirmed and
            0 <= node.now()-h['last_seen_sim_time'] < 120]


def parked_poses(node):
    cfg = getattr(node, 'config', {})
    return cfg.get('parked_poses', cfg.get('bench_peer_starts'))


class Mission(Node):
    def __init__(self):
        super().__init__('autonomous_mission')
        use_sim_time = self.declare_parameter('simulation', True).value
        self.set_parameters([Parameter('use_sim_time', value=use_sim_time)])
        self.declare_parameter('config', '')
        self.declare_parameter('output', '')
        self.config = yaml.safe_load(Path(self.get_parameter('config').value).read_text())
        self.base_frame = self.config.get('base_frame', 'base_footprint')
        self.axle_offset = self.config.get('axle_offset_m', AXLE_OFFSET_X)
        self.output = Path(self.get_parameter('output').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.tf, self.grid, self.targets, self.odom = Buffer(), None, [], None
        self.pending_goal = self.action_result = self.cancel_request = self.action_name = None
        self.stage = StageOne(self) if self.config.get('stage1') else None
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_grid, qos)
        self.create_subscription(String, '/autonomy/targets', self.on_targets, qos)
        self.hints = []
        self.create_subscription(String, '/autonomy/observation_hints',
                                 lambda msg: setattr(self, 'hints', json.loads(msg.data)), qos)
        self.create_subscription(Odometry, '/odom', lambda msg: setattr(self, 'odom', msg), qos_profile_sensor_data)
        self.heartbeat = self.create_publisher(Empty, '/autonomy/heartbeat', 10)
        self.stop = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.events = self.create_publisher(String, '/autonomy/events', 10)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_action = ActionClient(self, Spin, '/spin')
        self.goal_handle = None
        self.state = 'starting'
        self.history, self.trajectory, self.visited = [], [], []
        self.observation_visited = []
        self.surveyed = []
        self.surveyed_axle = []
        self.perception_status = {}
        self.create_subscription(String, '/autonomy/perception_status',
            lambda msg: setattr(self, 'perception_status', json.loads(msg.data)), qos)
        self.camera_info = None
        self.create_subscription(CameraInfo, '/camera/camera_info',
            lambda msg: setattr(self, 'camera_info', msg), qos_profile_sensor_data)
        self.failed_goals = []
        self.consecutive_failures = 0
        self.last_action_result = {}
        self.start_time = None
        self.last_sample = -1.0
        self.recent_motion = deque(maxlen=600)
        self.retracing = False
        self.nav_successes = 0
        self.observation_successes = 0
        self.guard_detail, self.guard_received = {}, 0.
        self.create_subscription(String, '/autonomy/guard_detail', self.on_guard, 10)

    def on_guard(self, msg):
        self.guard_detail = json.loads(msg.data)
        self.guard_received = time.monotonic()

    def on_grid(self, msg):
        if self.stage:
            if not self.stage.receiving() or not self.stage.clock.start <= stamp(msg) <= self.now()+1e-8:
                return
            if self.stage.pending:
                self.stage.record_progress()
            if self.grid is not None and stamp(msg) < stamp(self.grid):
                return
            if self.config.get('console_telemetry'):
                self.stage.exclude_parked_returns(msg)
        self.grid = msg

    def on_targets(self, msg):
        if self.stage and not self.stage.receiving():
            return
        previous = {target['id'] for target in self.targets}
        targets = json.loads(msg.data)
        if self.stage and any(not self.stage.clock.start <= row['last_seen_sim_time'] <= self.now()+1e-8
                              for row in targets):
            return
        if self.stage:
            self.stage.record_progress()
        self.targets = targets
        for target in self.targets:
            if target['id'] not in previous:
                self.transition('target_confirmed', target_id=target['id'],
                                observations=target['observations'])

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def position(self):
        try:
            sample = self.tf.lookup_transform('map', self.base_frame, Time())
            tr, stamp = sample.transform, sample.header.stamp
            self.pose_stamp = stamp.sec+stamp.nanosec*1e-9
            if self.now()-self.pose_stamp > 1.0:
                return None
            return tr.translation.x, tr.translation.y, yaw(tr.rotation)
        except TransformException:
            return None

    def recovery_odom(self):
        odom = self.odom
        if odom is None or not -.05 <= self.now()-stamp(odom) <= .30:
            return None
        p = odom.pose.pose
        sample = stamp(odom), p.position.x, p.position.y, yaw(p.orientation)
        return sample if all(math.isfinite(v) for v in sample) else None

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.025)
        if self.stage:
            self.stage.check()
        self.heartbeat.publish(Empty())
        now = self.now()
        if self.config.get('real_footprint') and not self.retracing:
            sample = self.recovery_odom()
            if sample and (not self.recent_motion or sample[0]-self.recent_motion[-1][0] >= .08):
                self.recent_motion.append(sample)
        position = self.position()
        if self.stage:
            self.stage.sample(position)
        if position and now-self.last_sample > 0.1:
            self.trajectory.append([now, *position])
            self.last_sample = now
        if self.start_time is not None and now-self.start_time > self.config['mission_timeout_sim_seconds']:
            raise RuntimeError('Mission simulation time budget exceeded')

    def wait(self, predicate, wall_timeout, description):
        deadline = time.monotonic()+wall_timeout
        while time.monotonic() < deadline:
            self.tick()
            if predicate():
                return
        raise RuntimeError('Timed out: '+description)

    def transition(self, state, **data):
        self.state = state
        event = {'state': state, 'sim_time': self.now(), 'robot_id': 'robot_1',
                 'robot_pose_map': self.position(), **data}
        if getattr(self, 'stage', None) and self.stage.clock.start is not None:
            event['stage_s'] = (self.stage.cutoff if self.stage.reason else self.now()) - self.stage.clock.start
        self.history.append(event)
        self.events.publish(String(data=json.dumps(event)))
        with open(self.output/'events.jsonl', 'a') as file:
            file.write(json.dumps(event)+'\n')
        self.get_logger().info(json.dumps(event))

    def action(self, client, goal, timeout_sim=90):
        self.last_action_result = {'reason': 'pending'}
        self.wait(lambda: client.server_is_ready(), 90, 'Nav2 action server')
        self.action_name = 'navigate_to_pose' if isinstance(goal, NavigateToPose.Goal) else 'spin'
        self.action_result = self.cancel_request = None
        self.pending_goal = future = client.send_goal_async(goal, feedback_callback=feedback_logger(self, self.output, type(goal).__name__))
        self.wait(future.done, 10, 'goal acceptance')
        self.goal_handle = future.result()
        self.pending_goal = None
        if not self.goal_handle.accepted:
            self.last_action_result = {'reason': 'goal_rejected', 'accepted': False}
            self.goal_handle = None
            return False
        self.action_result = result = self.goal_handle.get_result_async()
        start, deadline = self.now(), time.monotonic()+max(120, timeout_sim*5)
        stalled_since, stalled_pose = None, None
        progress_since, progress_pose = start, self.position()
        while not result.done():
            self.tick()
            detail = self.guard_detail
            blocked = (time.monotonic()-self.guard_received < 1.5 and
                       detail.get('reason') in ('predicted_collision', 'footprint_obstacle', 'peer_wait'))
            pose = self.position()
            moved = (pose is None or stalled_pose is None or math.dist(pose[:2], stalled_pose[:2]) > .02
                     or abs(math.atan2(math.sin(pose[2]-stalled_pose[2]), math.cos(pose[2]-stalled_pose[2]))) > .05)
            if not blocked or moved:
                stalled_since, stalled_pose = (self.now(), pose) if blocked else (None, None)
            if (pose is None or progress_pose is None
                    or math.dist(pose[:2], progress_pose[:2]) > .10
                    or abs(math.atan2(math.sin(pose[2]-progress_pose[2]), math.cos(pose[2]-progress_pose[2]))) > .25):
                progress_since, progress_pose = self.now(), pose
            stall_limit = self.config.get('guard_stall_sim_seconds', 0.)
            nav_stall_limit = self.config.get('nav_stall_sim_seconds', 0.) if isinstance(goal, NavigateToPose.Goal) else 0.
            guard_stalled = bool(stall_limit and stalled_since is not None and self.now()-stalled_since >= stall_limit)
            nav_stalled = bool(nav_stall_limit and self.now()-progress_since >= nav_stall_limit)
            reassigned = getattr(self, 'assignment_cancelled', False)
            arrival = getattr(self, 'navigation_arrival', None)
            inside_zone = bool(not reassigned and arrival and arrival())
            if inside_zone or reassigned or guard_stalled or nav_stalled or self.now()-start > timeout_sim or time.monotonic() > deadline:
                self.cancel_request = cancel = self.goal_handle.cancel_goal_async()
                self.wait(cancel.done, 10, 'goal cancellation')
                self.wait(result.done, 15, 'cancelled goal result')
                self.goal_handle = None
                self.stop.publish(Twist())
                reason = 'rescue_region_reached' if inside_zone else 'reassigned' if reassigned else 'guard_stalled' if guard_stalled else 'nav_stalled' if nav_stalled else 'timeout'
                self.last_action_result = {'reason': reason, 'accepted': True,
                                           'elapsed_sim_seconds': self.now()-start,
                                           'cancelled_status': result.result().status,
                                           'escape_v_w': detail.get('escape_v_w') if (guard_stalled or nav_stalled) else None}
                if guard_stalled:
                    self.transition('guard_stalled', guard_detail=detail)
                return inside_zone and not getattr(self, 'assignment_cancelled', False)
        value = result.result()
        self.goal_handle = None
        self.stop.publish(Twist())
        self.last_action_result = {'reason': 'action_result', 'accepted': True,
                                   'status': value.status,
                                   'error_code': getattr(value.result, 'error_code', None),
                                   'error_msg': getattr(value.result, 'error_msg', '')}
        return value.status == 4

    def scan(self, radians=2*math.pi, required=True):
        grid = self.grid
        pose = self.position()
        spin_center = planning_position(pose, getattr(self, 'axle_offset', AXLE_OFFSET_X)) if pose is not None else None
        grid_data = mask_peers(np.array(grid.data).reshape(grid.info.height, grid.info.width),
                               grid.info.resolution,
                               (grid.info.origin.position.x, grid.info.origin.position.y),
                               parked_poses(self))
        clearance = clearance_at(grid_data,
                                 grid.info.resolution,
                                 (grid.info.origin.position.x, grid.info.origin.position.y), spin_center)
        if clearance < self.config['observation_clearance_m']:
            self.transition('observation_deferred', clearance_m=clearance,
                            reason='Continue mapping in transit; insufficient space for a full spin')
            return False
        goal = Spin.Goal()
        goal.target_yaw = radians
        goal.time_allowance = Duration(seconds=65).to_msg()
        camera_required = self.config.get('require_survey_camera_progress', False)
        camera_frames_before = getattr(self, 'perception_status', {}).get('processed_frames', 0)
        scan_started = self.now() if camera_required else None
        self.transition('scanning', radians=radians)
        succeeded = self.action(self.spin_action, goal, timeout_sim=70)
        if not succeeded:
            self.transition('observation_incomplete', reason='Nav2 observation spin could not finish')
            if required:
                raise RuntimeError('Initial autonomous observation spin failed')
        if succeeded and camera_required:
            def fresh_camera():
                status = self.perception_status
                stamp = status.get('last_processed_image_stamp')
                return (stamp is not None and stamp >= scan_started
                        and 0 <= self.now()-stamp <= 2.0
                        and status.get('processed_frames', 0)-camera_frames_before >= 10)
            self.wait(fresh_camera, 5., 'fresh processed camera frames during survey')
        pose = self.position()
        if succeeded and pose is not None:
            self.surveyed.append(pose[:2])
            if hasattr(self, 'surveyed_axle'):
                self.surveyed_axle.append(planning_position(pose, getattr(self, 'axle_offset', AXLE_OFFSET_X)))
            self.transition('survey_completed', survey_count=len(self.surveyed))
        return succeeded

    def navigate(self, x, y, heading, purpose):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = planning_position((float(x), float(y), heading), getattr(self, 'axle_offset', AXLE_OFFSET_X))
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        self.transition('navigating', purpose=purpose, goal_map=[x, y, heading])
        result = self.action(self.nav, goal, timeout_sim=self.config.get('navigation_timeout_sim_seconds', 100))
        self.transition('navigation_result', purpose=purpose, succeeded=result,
                        goal_map=[x, y, heading], action_result=self.last_action_result)
        self.last_escape_succeeded = False
        if self.config.get('real_footprint'):
            reason = self.last_action_result
            if (not result and (reason.get('error_code') in (205, 208)
                    or (reason.get('reason') in ('guard_stalled','nav_stalled','timeout')
                        and reason.get('cancelled_status') == 5))):
                self.last_escape_succeeded = self.retrace_motion()
            return result
        if (not result and self.last_action_result.get('error_code') in (205,208)
                and self.config.get('global_planner_radius_m') and self.recover_planning_clearance()):
            self.transition('navigation_retry', purpose=purpose, reason='planner_start_clearance_restored')
            result=self.action(self.nav,goal,timeout_sim=self.config.get('navigation_timeout_sim_seconds',100))
            self.transition('navigation_result', purpose=purpose, succeeded=result, attempt=2,
                            goal_map=[x,y,heading], action_result=self.last_action_result)
        self.last_escape_succeeded = False
        if (not result and self.last_action_result.get('reason') in ('guard_stalled', 'nav_stalled', 'timeout')
                and self.last_action_result.get('cancelled_status') == 5):
            cmd = self.last_action_result.get('escape_v_w')
            if cmd:
                self.last_escape_succeeded = bool(self.escape_guard(cmd))
            if not self.last_escape_succeeded and self.last_action_result.get('reason') in ('nav_stalled', 'timeout'):
                if self.recover_planning_clearance():
                    self.last_escape_succeeded = True
                else:
                    self.last_escape_distance = 0.
                    if self.escape_guard([-0.05, 0.0]):
                        self.last_escape_succeeded = True
                    elif getattr(self, 'last_escape_distance', 0.) < .05:
                        self.last_escape_succeeded = bool(self.escape_guard([0.05, 0.0]))
        return result

    def retrace_motion(self):
        """After Nav2 stops, backtrack on measured odometry via the live guard."""
        current = self.recovery_odom()
        history = list(self.recent_motion)
        if current and (not history or current[0] > history[-1][0]):
            history.append(current)
        route = reverse_route(history)
        if current is None or not route or self.goal_handle is not None:
            self.transition('retrace_unavailable', reason='no_recent_trajectory')
            return False
        self.transition('retrace_started', waypoints=len(route), requested_distance_m=.30)
        self.retracing = True
        deadline = time.monotonic()+14.
        crossed = 0
        stopped_reason = 'completed'
        progress_at = time.monotonic()
        progress_pose = current[1:]
        leg_start = current[1:]
        try:
            for target in route:
                while True:
                    self.tick()
                    current = self.recovery_odom()
                    now = time.monotonic()
                    if getattr(self, 'assignment_cancelled', False):
                        stopped_reason = 'assignment_changed'
                        break
                    if current is None or now-self.guard_received > .5:
                        self.stop.publish(Twist())
                        if now < deadline and now-progress_at < 1.:
                            continue
                        stopped_reason = 'stale_odometry' if current is None else 'stale_guard'
                        break
                    pose = current[1:]
                    if (math.dist(pose[:2], progress_pose[:2]) >= .012
                            or abs(math.remainder(pose[2]-progress_pose[2], math.tau)) >= .07):
                        progress_pose, progress_at = pose, now
                    if now >= deadline or now-progress_at > 2.:
                        stopped_reason = 'guard_or_progress_timeout'
                        break
                    v, w, arrived = recovery_twist(leg_start, target, pose)
                    if arrived:
                        crossed += 1
                        leg_start = target
                        break
                    if v == w == 0.:
                        stopped_reason = 'trajectory_tracking_deviation'
                        break
                    command = Twist()
                    command.linear.x, command.angular.z = v, w
                    self.stop.publish(command)
                if stopped_reason != 'completed':
                    break
        finally:
            self.stop.publish(Twist())
            self.retracing = False
            if crossed or stopped_reason not in ('stale_guard', 'stale_odometry'):
                self.recent_motion.clear()
        self.transition('retrace_result', reason=stopped_reason, reached_waypoints=crossed,
                        planned_waypoints=len(route), guard_reason=self.guard_detail.get('reason'))
        return crossed == len(route)

    def recover_planning_clearance(self):
        """An ended Nav2 action may leave its start inside the inflated map."""
        pose=self.position()
        grid=self.grid
        if pose is None or grid is None or time.monotonic()-self.guard_received>1.5:
            return False
        target=self.config.get('exploration_clearance_m',self.config['global_planner_radius_m']+.01)
        peers = parked_poses(self)
        grid_data = mask_peers(np.asarray(grid.data).reshape(grid.info.height,grid.info.width),
                               grid.info.resolution,(grid.info.origin.position.x,grid.info.origin.position.y), peers)
        plan=planning_escape(grid_data,
            grid.info.resolution,(grid.info.origin.position.x,grid.info.origin.position.y),
            pose,target,getattr(self, 'axle_offset', AXLE_OFFSET_X))
        if plan is None:
            return False
        self.transition('planning_escape_started', **plan)
        start=self.now();deadline=time.monotonic()+15.;succeeded=False
        try:
            while self.now()-start<8. and time.monotonic()<deadline:
                self.tick()
                current=self.position();grid=self.grid
                if current is None or time.monotonic()-self.guard_received>1.5 or self.guard_detail.get('reason')=='stale_input':
                    break
                stamp=grid.header.stamp
                if self.now()-(stamp.sec+stamp.nanosec*1e-9)>3.:
                    break
                available=clearance_at(np.asarray(grid.data).reshape(grid.info.height,grid.info.width),
                    grid.info.resolution,(grid.info.origin.position.x,grid.info.origin.position.y),planning_position(current, getattr(self, 'axle_offset', AXLE_OFFSET_X)))
                if available>=target:
                    succeeded=True
                    break
                if math.dist(current[:2],pose[:2])>=.35:
                    break
                command=Twist();command.linear.x=plan['v']
                self.stop.publish(command)
        finally:
            self.stop.publish(Twist())
        self.transition('planning_escape_result', succeeded=succeeded, elapsed_sim_seconds=self.now()-start)
        return succeeded

    def wait_for_blocked_retry(self):
        """No alternative remains: allow one old exclusion to be retried soon."""
        delay=min(5.,max(.1,min(g[2] for g in self.failed_goals)
                           +self.config.get('failed_goal_cooldown_sim_seconds',120.)-self.now()))
        self.transition('waiting_for_blocked_retry', delay_sim_seconds=delay,
                        consecutive_failures=self.consecutive_failures)
        self.stop.publish(Twist())
        until=self.now()+delay
        self.wait(lambda:self.now()>=until,30.,'bounded blocked-goal retry delay')
        self.failed_goals.remove(min(self.failed_goals,key=lambda g:g[2]))

    def escape_guard(self, command):
        """Nav2 has acknowledged cancellation before this bounded recovery starts."""
        detail = self.guard_detail
        start_pose = self.position()
        if (time.monotonic()-self.guard_received > 1.5 or not command or start_pose is None
                or abs(command[0]) > .05 or command[1] != 0.):
            self.transition('escape_unavailable', guard_detail=detail)
            return False
        self.transition('escape_started', requested_v_w=command)
        start, deadline = self.now(), time.monotonic()+max(12., self.config.get('escape_max_sim_seconds', 4.)*2.5)
        succeeded, reason = False, 'bounded_distance_or_time'
        min_dist = float(self.config.get('escape_min_distance_m', .05))
        target_dist = max(min_dist, float(self.config.get('escape_target_distance_m', min_dist)))
        max_dist = max(target_dist, float(self.config.get('escape_max_distance_m', .20)))
        try:
            while self.now()-start < self.config.get('escape_max_sim_seconds', 4.) and time.monotonic()<deadline:
                msg = Twist()
                msg.linear.x = command[0]
                self.stop.publish(msg)  # Same live swept-footprint guard as every Nav2 command.
                self.tick()
                pose, detail = self.position(), self.guard_detail
                if pose is None or time.monotonic()-self.guard_received > 1.5 or (self.now()-start > .5 and detail.get('reason') == 'stale_input'):
                    reason = 'stale_pose_or_guard'
                    break
                distance = math.dist(pose[:2], start_pose[:2])
                if distance >= min_dist and (detail.get('clearance_m') or 0.) >= .04:
                    succeeded, reason = True, 'clearance_restored'
                    if distance >= target_dist:
                        break
                if distance >= max_dist:
                    break
                if self.now()-start > 1.5 and detail.get('reason') == 'predicted_collision':
                    reason = 'escape_blocked'
                    break
        finally:
            self.stop.publish(Twist())
        final_pose = self.position()
        self.last_escape_distance = math.dist(final_pose[:2], start_pose[:2]) if final_pose is not None else 0.
        self.transition('escape_result', succeeded=succeeded, reason=reason,
                        elapsed_sim_seconds=self.now()-start, start_pose_map=start_pose)
        return succeeded

    def wait_for_navigation(self):
        for name in ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']:
            client = self.create_client(GetState, f'/{name}/get_state')
            self.wait(client.service_is_ready, 90, name+' lifecycle service')
            deadline = time.monotonic()+90
            while True:
                future = client.call_async(GetState.Request())
                self.wait(future.done, 10, name+' state response')
                if future.result().current_state.id == 3:
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError(name+' did not activate')
                until = time.monotonic()+0.3
                while time.monotonic() < until:
                    self.tick()
            self.destroy_client(client)

    def targets_ready(self):
        required = set(self.config.get('required_marker_ids', []))
        return required.issubset({t['id'] for t in self.targets}) if required else bool(self.targets)

    def camera_model(self):
        info=self.camera_info
        if info is None or not info.width or not info.height or any(abs(v)>1e-8 for v in info.d):return None
        try:transform=self.tf.lookup_transform(self.base_frame,self.config['optical_frame'],Time())
        except TransformException:return None
        return {'K':np.asarray(info.k).reshape(3,3),'width':info.width,'height':info.height,
                'base_from_optical':matrix(transform.transform)}

    def prioritize_marker(self, candidate, options):
        """Defer only transit spins with an immediately usable camera viewpoint."""
        if candidate.get('final_viewpoint', True) or not self.config.get('camera_aware_observation'):
            return False
        hints = fresh_hints(self)
        if not hints:
            return False
        camera, pose, grid = self.camera_model(), self.position(), self.grid
        if camera is None or pose is None or grid is None:
            return False
        origin = grid.info.origin.position
        goals = camera_observation_goals(
            np.asarray(grid.data).reshape(grid.info.height, grid.info.width), grid.info.resolution,
            (origin.x, origin.y), pose, self.observation_visited, hints, camera,
            **options, marker_size=self.config['marker_size_m'])
        if not goals or not goals[0]['final_viewpoint']:
            return False
        self.transition('survey_deferred_for_marker', target_id=goals[0]['hint_id'])
        return True

    def select_exploration_goal(self, inputs, hints, options, exhaustive, pending_surface):
        """Keep routing and viewpoint priority separate from task execution."""
        candidates=[]
        mapped_targets = catalogue_complete(self)
        if mapped_targets:
            pending_surface = None
        if pending_surface is not None:
            candidates = committed_goal(*inputs[:4], pending_surface, **options)
            if not candidates:
                self.transition('observation_route_invalidated', destination=pending_surface)
                pending_surface = None
        if not candidates and (exhaustive or not self.targets_ready()) and hints:
            if self.config.get('camera_aware_observation',False):
                camera=self.camera_model()
                if camera is not None:
                    candidates=camera_observation_goals(*inputs[:-1],self.observation_visited,hints,camera,
                        **options,marker_size=self.config['marker_size_m'])
                if not candidates:
                    self.transition('no_camera_viewpoint',hint_ids=[h['id'] for h in hints],
                                    camera_geometry_available=camera is not None)
            else:
                candidates=observation_goals(*inputs[:-1],self.observation_visited,hints,**options,
                    standoff=self.config.get('observation_standoff_m',1.0))
        purpose = ('surface_observation' if pending_surface is not None else 'marker_observation') if candidates else 'exploration_frontier'
        if not candidates:
            frontier_opts = dict(options)
            if mapped_targets:
                frontier_opts['min_opening_m'] = 2*(HALF_WIDTH+SAFETY_MARGIN)
            if self.config.get('min_frontier_cells'):
                frontier_opts['min_frontier_cells'] = int(self.config['min_frontier_cells'])
            if self.config.get('frontier_distance_power'):
                frontier_opts['distance_power'] = float(self.config['frontier_distance_power'])
            if self.config.get('frontier_heading_weight'):
                frontier_opts['heading_weight'] = float(self.config['frontier_heading_weight'])
            candidates = frontier_goals(*inputs, **frontier_opts)
        min_targets = int(self.config.get('expected_target_count', 0))
        skip_surface = bool(self.config.get('skip_surface_observation', False)) and (
            min_targets <= 0 or len(self.targets) >= min_targets)
        if not candidates and not mapped_targets and not skip_surface and (exhaustive or not self.targets_ready()):
            visibility_range = self.config.get('surface_visibility_range_m') if exhaustive else None
            surveys = self.surveyed_axle if visibility_range is not None else self.surveyed
            survey_inputs = (*inputs[:4], surveys) if exhaustive else inputs
            view_clearance = self.config.get('surface_viewpoint_clearance_m')
            if view_clearance is None:
                view_clearance = (self.config['observation_clearance_m'] + .10) if exhaustive else None
            cov_opts = dict(options)
            if self.config.get('surface_dedup_radius_m') is not None:
                cov_opts['visibility_dedup_radius'] = float(self.config['surface_dedup_radius_m'])
            if self.config.get('min_surface_gain'):
                cov_opts['min_surface_gain'] = int(self.config['min_surface_gain'])
            if self.config.get('frontier_distance_power'):
                cov_opts['distance_power'] = float(self.config['frontier_distance_power'])
            if self.config.get('frontier_heading_weight'):
                cov_opts['heading_weight'] = float(self.config['frontier_heading_weight'])
            candidates = coverage_goals(*survey_inputs, **cov_opts,
                visited_radius=self.config.get('surface_observation_spacing_m', .65),
                viewpoint_clearance=view_clearance, allow_stationary=exhaustive,
                visibility_range=visibility_range)
            purpose = 'surface_observation'
        # Prefer staging a large heading change in open space. Do not
        # globally inflate away narrow passages that can be traversed straight.
        if self.config.get('turn_staging_clearance_m'):
            prefer_turn_space(candidates, *inputs[:4], self.config['turn_staging_clearance_m'])
        return candidates, purpose, pending_surface

    def run(self):
        result = {'status': 'failed', 'practice_parameters': self.config}
        stage = getattr(self, 'stage', None)
        reason = 'exception'
        try:
            self.wait(lambda: self.grid is not None and self.position() is not None and self.odom is not None,
                      90, 'SLAM, TF and odometry')
            self.wait_for_navigation()
            if stage:
                stage.ready = True
            else:
                self.start_time = self.now()
            self.transition('exploring')
            self.scan(required=self.config.get('initial_observation_required', True))
            exhaustive = self.config.get('exploration_completion') == 'reachable_viewpoints_exhausted'
            exhausted = False
            completion_basis = 'reachable_viewpoints_exhausted'
            pending_surface = None
            completion_pending = False
            for _ in range(self.config['exploration_max_goals']):
                grid = self.grid
                grid_origin = (grid.info.origin.position.x, grid.info.origin.position.y)
                grid_data = mask_peers(np.array(grid.data).reshape(grid.info.height, grid.info.width),
                                       grid.info.resolution, grid_origin, parked_poses(self))
                inputs = (grid_data, grid.info.resolution,
                          grid_origin, self.position(), self.visited)
                hints = fresh_hints(self)
                cooldown = self.config.get('failed_goal_cooldown_sim_seconds', 0.)
                self.failed_goals = [g for g in self.failed_goals if self.now()-g[2] < cooldown]
                options = {'clearance': self.config['exploration_clearance_m'],
                           'blocked_goals': [g[:2] for g in self.failed_goals],
                           'segment_length': self.config.get('navigation_segment_length_m', .9),
                           'axle_offset': getattr(self, 'axle_offset', AXLE_OFFSET_X)}
                candidates, purpose, pending_surface = self.select_exploration_goal(
                    inputs, hints, options, exhaustive, pending_surface)
                self.transition('frontiers_selected' if purpose == 'exploration_frontier' else 'observation_viewpoints_selected',
                                candidates=candidates[:5])
                if not candidates:
                    if self.failed_goals:
                        # A historical failure does not imply unfinished work. Check
                        # whether temporary exclusions actually hide a remaining goal.
                        unblocked = dict(options, blocked_goals=[])
                        remaining, _, _ = self.select_exploration_goal(inputs, hints, unblocked, exhaustive, None)
                        if remaining:
                            self.transition('no_safe_alternative', blocked_goals=self.failed_goals,
                                            remaining_candidates=remaining[:3])
                            if exhaustive or not self.targets_ready():
                                self.wait_for_blocked_retry()
                                pending_surface=None
                                completion_pending = False
                                continue
                    recheck_seconds = float(self.config.get('completion_recheck_seconds', 0.))
                    if exhaustive and recheck_seconds > 0 and not completion_pending:
                        stamp = grid.header.stamp
                        previous_stamp = (stamp.sec, stamp.nanosec)
                        settle_until = self.now() + recheck_seconds
                        self.transition('completion_pending', settle_seconds=recheck_seconds)
                        self.stop.publish(Twist())
                        # Rebuild all inputs on the next iteration. A new map
                        # plus a bounded detector settling interval prevents a
                        # single stale empty selection from ending exploration.
                        self.wait(lambda: self.now() >= settle_until
                                  and self.grid is not None
                                  and (self.grid.header.stamp.sec, self.grid.header.stamp.nanosec) > previous_stamp
                                  and self.position() is not None,
                                  max(10., recheck_seconds * 3.),
                                  'completion recheck: fresh map and detection settling')
                        completion_pending = True
                        continue
                    exhausted = True
                    if catalogue_complete(self):
                        completion_basis = 'practice_catalogue_and_frontiers_complete'
                    self.transition('exploration_exhausted', completion_basis=completion_basis,
                                    confirmed_targets=len(self.targets))
                    break
                completion_pending = False
                candidate = candidates[0]
                if exhaustive and purpose == 'surface_observation' and pending_surface is None:
                    pending_surface = dict(x=candidate.get('frontier_x', candidate['x']),
                        y=candidate.get('frontier_y', candidate['y']),
                        yaw=candidate.get('final_yaw', candidate['yaw']), score=candidate['score'])
                    self.transition('observation_destination_committed', destination=pending_surface)
                if self.navigate(candidate['x'], candidate['y'], candidate['yaw'], purpose):
                    self.visited.append((candidate['x'], candidate['y']))
                    self.consecutive_failures = 0
                    if purpose == 'marker_observation' and candidate.get('final_viewpoint', False):
                        self.observation_visited.append((candidate['x'], candidate['y']))
                        # Let several fresh camera frames arrive at the final heading.
                        until=self.now()+self.config.get('observation_settle_seconds',1.)
                        self.wait(lambda: self.now() >= until or any(t['id']==candidate['hint_id'] for t in self.targets),
                                  8, 'camera observation after arrival')
                        camera=self.camera_model();position=self.position()
                        hint=next((h for h in hints if h['id']==candidate['hint_id']),None)
                        framing=marker_framing(position,hint,camera,self.config['marker_size_m']) if camera is not None and position and hint else None
                        self.transition('observation_check',target_id=candidate['hint_id'],
                            confirmed=any(t['id']==candidate['hint_id'] for t in self.targets),actual_pose_framing=framing)
                    if purpose == 'exploration_frontier':
                        self.nav_successes += 1
                    else:
                        self.observation_successes += 1
                    # Observe from the newly reached frontier, not a prerecorded waypoint.
                    if exhaustive and catalogue_complete(self):
                        pending_surface = None
                        self.transition('survey_skipped', reason='all_practice_markers_confirmed')
                        continue
                    transit = (exhaustive and (
                                   purpose == 'surface_observation'
                                   or (purpose == 'exploration_frontier' and self.config.get('skip_frontier_transit_scan', False)))
                               and not candidate.get('final_viewpoint', True))
                    if stage and purpose == 'exploration_frontier' and self.prioritize_marker(candidate, options):
                        # Replan on the next iteration. Never mark this location surveyed.
                        continue
                    scan_spacing = float(self.config.get('min_frontier_scan_spacing_m', 0.))
                    pose_now = self.position()
                    recently_surveyed = (
                        purpose == 'exploration_frontier' and scan_spacing > 0. and pose_now is not None
                        and any(math.hypot(pose_now[0]-s[0], pose_now[1]-s[1]) < scan_spacing for s in self.surveyed))
                    if not transit and not recently_surveyed and (exhaustive or not (self.config.get('task_mode')=='mapping_only' and self.targets_ready())):
                        self.scan(required=False)
                    if purpose == 'surface_observation' and not transit:
                        self.surveyed.append((candidate['x'], candidate['y']))
                        if hasattr(self, 'surveyed_axle'):
                            self.surveyed_axle.append((candidate['x'], candidate['y']))
                        pending_surface = None
                else:
                    pending_surface = None
                    if getattr(self, 'last_escape_succeeded', False):
                        self.consecutive_failures = 0
                    else:
                        self.consecutive_failures += 1
                    if cooldown > 0:
                        self.failed_goals.append((candidate['x'], candidate['y'], self.now()))
                        self.transition('goal_temporarily_blocked', goal_map=[candidate['x'], candidate['y']],
                                        cooldown_sim_seconds=cooldown,
                                        consecutive_failures=self.consecutive_failures)
                    limit = self.config.get('max_consecutive_navigation_failures', 0)
                    if limit and self.consecutive_failures >= limit:
                        raise RuntimeError('Repeated navigation failures; stopped for offline diagnosis')
                if not exhaustive and self.targets_ready() and self.nav_successes >= self.config['exploration_min_goals']:
                    break
            # Mapping can progress through surface or camera viewpoints even
            # when no frontier-labelled action succeeds. Task 1 accepts any
            # successful exploration navigation; legacy demos retain their rule.
            completed_goals = self.nav_successes + self.observation_successes if exhaustive else self.nav_successes
            if completed_goals < self.config['exploration_min_goals']:
                raise RuntimeError('Insufficient successful exploration navigation')
            if exhaustive and not exhausted:
                raise RuntimeError('Exploration goal budget exhausted before coverage completion')
            if not exhaustive or self.config.get('required_marker_ids'):
                self.wait(self.targets_ready, 20, 'all required ArUco targets')
            if stage:
                stage.check()
                raise StageEnded(completion_basis)
            # Freeze Task 1 outputs; new detections cannot silently add rescue targets.
            frozen = json.loads(json.dumps(self.targets))
            self.transition('handover', targets=frozen, completed_frontier_goals=self.nav_successes)
            saved = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(self.output/'map'),
                                    '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=15.0'],
                                   capture_output=True, text=True, timeout=30)
            (self.output/'map_saver.log').write_text(saved.stdout+saved.stderr)
            if saved.returncode or not (self.output/'map.yaml').exists():
                raise RuntimeError('Task 1 map export failed')
            export_handover(self.output, frozen, self.now(),
                            'reachable_viewpoints_exhausted' if exhaustive else 'required_targets_found')
            if self.config.get('task_mode') == 'mapping_only':
                self.transition('completed', required_marker_ids=self.config.get('required_marker_ids', []))
                result.update(status='completed', completed_sim_time=self.now())
                return True
            target = frozen[0]
            x, y, heading = rescue_goal(target, self.config['rescue_standoff_m'])
            self.transition('rescue_assigned', target_id=target['id'], goal_map=[x, y, heading])
            if not self.navigate(x, y, heading, 'normal_rescue'):
                raise RuntimeError('Navigation to perceived rescue zone failed')
            self.transition('dwelling', target_id=target['id'])
            inside_since, started = None, self.now()
            dwell_deadline = time.monotonic()+90
            while self.now()-started < 30:
                self.tick()
                if time.monotonic() > dwell_deadline:
                    raise RuntimeError('Rescue dwell clock stalled')
                position = self.position()
                self.stop.publish(Twist())
                velocity = self.odom.twist.twist
                inside = position is not None and math.hypot(position[0]-x, position[1]-y) <= self.config['rescue_radius_m']
                odom_stamp = self.odom.header.stamp
                fresh = self.now()-(odom_stamp.sec+odom_stamp.nanosec*1e-9) < 0.7
                stationary = fresh and abs(velocity.linear.x) < 0.02 and abs(velocity.angular.z) < 0.03
                if inside and stationary:
                    if inside_since is None:
                        inside_since = self.now()
                    if self.now()-inside_since >= self.config['dwell_seconds']:
                        break
                else:
                    inside_since = None
            else:
                raise RuntimeError('Continuous rescue dwell was not satisfied')
            self.transition('completed', target_id=target['id'], dwell_started_sim_time=inside_since,
                            dwell_seconds=self.now()-inside_since)
            result.update(status='completed', target=target, rescue_goal_map=[x, y, heading],
                          completed_frontier_goals=self.nav_successes, dwell_started_sim_time=inside_since,
                          completed_sim_time=self.now())
        except StageEnded as exc:
            reason = str(exc)
        except (Exception, KeyboardInterrupt) as exc:
            result['error'] = str(exc) or 'Interrupted'
            if not stage:
                self.transition('failed', reason=result['error'])
        finally:
            result['completed_frontier_goals'] = self.nav_successes
            result['completed_observation_goals'] = self.observation_successes
            if stage:
                stage.finish(result, reason)
            else:
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
                for _ in range(10):
                    self.stop.publish(Twist())
                    rclpy.spin_once(self, timeout_sec=0.02)
            result['events'] = self.history
            result['trajectory_map'] = self.trajectory
            result['completed_surveys'] = self.surveyed
            result['completed_survey_axles'] = getattr(self, 'surveyed_axle', [])
            (self.output/'mission.json').write_text(json.dumps(result, indent=2)+'\n')
        return result['status'] in ('completed', 'partial')


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Mission()
    try:
        succeeded = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if succeeded else 1)
