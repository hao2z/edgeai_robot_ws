"""Stage 1 lifecycle for the single-threaded mission executor."""
import json
from dataclasses import asdict
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float64, String

from .drive_odometry import AXLE_OFFSET_X
from .fleet import fleet_scan
from .geometry import yaw
from .motion_safety import base_center_xy
from .stage_contract import Fleet, RobotState, StageClock
from .task1_artifacts import publish_snapshot


class StageEnded(Exception):
    pass


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


class StageOne:
    def __init__(self, node):
        self.node = node
        self.clock = StageClock(node.config['mission_timeout_sim_seconds'], node.now)
        self.fleet = Fleet(['robot_1', 'robot_2', 'robot_3', 'robot_4'],
                           node.config.get('state_max_age_s', 1.))
        self.robot_id = node.config.get('robot_id', 'robot_1')
        raw_standby = node.config.get('standby_robot_poses') or {}
        self.standby_poses = {
            str(k): (float(v[0]), float(v[1]), float(v[2]))
            for k, v in raw_standby.items() if str(k) != self.robot_id
        }
        self.reason = self.cutoff = None
        self.ready = False
        # References only. No disk I/O or arena geometry on the motion path.
        self.checkpoints = {}
        self.pending = [t for t in (180, 300, 360) if t < self.clock.budget]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Float64, '/stage1/start', lambda m: self.clock.begin(m.data), qos)
        node.create_subscription(Empty, '/stage1/end', lambda _: self.end('referee_stop'), 10)
        node.create_subscription(String, '/stage1/robot_state', self.on_peer, 10)
        self.halt = node.create_publisher(Empty, '/stage1/halt', qos)
        self.peer_starts = node.config.get('bench_peer_starts', {})
        self.peer_odom = {}
        self.peer_publisher = None
        if node.config.get('console_telemetry'):
            node.create_timer(.2, self.publish_view)
        if self.peer_starts:
            self.peer_publisher = node.create_publisher(LaserScan, '/peer_scan', qos_profile_sensor_data)
            for name in self.peer_starts:
                node.create_subscription(Odometry, f'/{name}/odom',
                    lambda message, name=name: self.peer_odom.__setitem__(name, message),
                    qos_profile_sensor_data)
            node.create_timer(.1, self.publish_peer_scan)

    def publish_view(self):
        if not self.receiving():
            return
        elapsed = self.clock.elapsed()
        payload = dict(elapsed=elapsed, robots=[asdict(r) for r in self.fleet.snapshot(elapsed)],
                       targets=self.node.targets)
        if self.node.config.get('real_footprint'):
            lines = []
            for event in self.node.history[-32:]:
                reason = event.get('reason') or (event.get('action_result') or {}).get('reason')
                detail = reason or event.get('purpose') or ''
                lines.append(f"{event.get('stage_s', 0):6.1f}s  {event['state']} {detail}".rstrip())
            payload['mapping_log'] = lines
        grid = self.node.grid
        if grid is not None:
            p = grid.info.origin.position
            payload['map'] = dict(width=grid.info.width, height=grid.info.height,
                                  origin=[p.x, p.y], resolution=grid.info.resolution,
                                  data=list(grid.data))
        tmp = self.node.output/'view.tmp'
        try:
            tmp.write_text(json.dumps(payload, allow_nan=False))
            tmp.replace(self.node.output/'view.json')
        except (ValueError, OSError) as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=5.)

    def exclude_parked_returns(self, grid):
        """Only classify occupied cells inside a live peer body as dynamic.

        Planning still masks the larger peer envelope and guard scans stay raw.
        Unknown cells and cells outside the actual chassis remain untouched.
        """
        if not (self.peer_starts or getattr(self,'standby_poses',{})) or not self.receiving():
            return
        meta = grid.info
        cells = np.frombuffer(grid.data, dtype=np.int8).reshape(meta.height, meta.width)
        rr, cc = np.where(cells > 25)
        xs = meta.origin.position.x + (cc+.5)*meta.resolution
        ys = meta.origin.position.y + (rr+.5)*meta.resolution
        for peer in self.fleet.snapshot(self.clock.elapsed()):
            if peer.source not in ('standby_odom','standby_pose') or peer.status != 'idle':
                continue
            c, s = math.cos(peer.yaw_rad), math.sin(peer.yaw_rad)
            dx, dy = xs-peer.x_m, ys-peer.y_m
            half_length = .21 if peer.source == 'standby_pose' else .22
            inside = (np.abs(dx*c+dy*s) <= half_length) & (np.abs(dy*c-dx*s) <= .17)
            cells[rr[inside], cc[inside]] = 0

    def publish_peer_scan(self):
        """Track the standby robots from their nominated starts and wheel odometry."""
        node = self.node
        pose = node.position()
        if pose is None:
            return
        now = node.now()
        samples = [dict(zip(('x', 'y', 'yaw'), pose))]
        for name, (x, y, heading) in self.peer_starts.items():
            msg = self.peer_odom.get(name)
            if msg is None or not 0 <= now-stamp(msg) <= .35:
                return
            p = msg.pose.pose.position
            c, s = math.cos(heading), math.sin(heading)
            samples.append(dict(x=x+c*p.x-s*p.y, y=y+s*p.x+c*p.y,
                                yaw=heading+yaw(msg.pose.pose.orientation)))
            if self.receiving() and stamp(msg) >= self.clock.start:
                v = msg.twist.twist
                status = 'idle' if abs(v.linear.x)<.02 and abs(v.angular.z)<.03 else 'executing'
                peer = RobotState(name.replace('robot', 'robot_'), 'standby_odom',
                    status, stamp(msg)-self.clock.start, True, samples[-1]['x'], samples[-1]['y'],
                    samples[-1]['yaw'], v.linear.x, v.angular.z)
                self.fleet.update(peer, self.clock.elapsed())
        self.peer_publisher.publish(fleet_scan(samples, 0, node.get_clock().now().to_msg()))

    def receiving(self):
        return (self.reason is None and self.clock.start is not None
                and self.clock.start <= self.node.now() < self.clock.start + self.clock.budget)

    def on_peer(self, msg):
        if not self.receiving():
            return
        try:
            sample = RobotState(**json.loads(msg.data))
            if sample.robot_id == self.robot_id:
                raise ValueError('Local state has a single owner')
            self.fleet.update(sample, self.clock.elapsed())
        except (ValueError, TypeError) as exc:
            self.node.get_logger().warning(f'Rejected peer telemetry: {exc}')

    def sample(self, pose):
        odom = self.node.odom
        if not self.receiving() or odom is None:
            return
        elapsed = self.clock.elapsed()
        sample = stamp(odom) - self.clock.start
        if pose is not None:
            sample = min(sample, self.node.pose_stamp - self.clock.start)
        if not 0 <= sample <= elapsed:
            return
        v = odom.twist.twist
        if pose is not None and self.node.config.get('center_offset_x'):
            pose = (*base_center_xy(*pose, self.node.config['center_offset_x']), pose[2])
        robot = RobotState(self.robot_id, 'ros_tf_odom', 'executing' if pose else 'unlocalized',
                           sample, pose is not None, *(pose or (None, None, None)),
                           v.linear.x, v.angular.z, 'stage1_exploration')
        self.fleet.update(robot, elapsed)
        self._refresh_standby(elapsed)

    def _refresh_standby(self, elapsed):
        for rid, (sx, sy, syaw) in self.standby_poses.items():
            cur = self.fleet.states.get(rid)
            if cur is not None and cur.source in ('no_telemetry', 'standby_pose'):
                self.fleet.update(
                    RobotState(rid, 'standby_pose', 'idle', elapsed, True,
                               sx, sy, syaw, 0.0, 0.0, None, 'map'),
                    elapsed,
                )

    def end(self, reason):
        if self.reason is not None:
            return
        self.record_progress()
        now = self.node.now()
        if self.clock.start is not None and now >= self.clock.start + self.clock.budget:
            reason, now = 'time_limit', self.clock.start + self.clock.budget
        self.reason, self.cutoff = reason, now
        self.halt.publish(Empty())
        self.node.stop.publish(Twist())

    def record_progress(self):
        if not self.pending or self.clock.start is None:
            return
        while self.pending and self.clock.elapsed() >= self.pending[0]:
            t = self.pending.pop(0)
            if self.node.grid is not None:
                self.checkpoints[t] = (self.node.grid, len(self.node.targets))

    def save_progress(self):
        for t, (grid, count) in self.checkpoints.items():
            pos = grid.info.origin.position
            np.savez_compressed(self.node.output/f'progress_{t}.npz',
                cells=np.asarray(grid.data).reshape(grid.info.height, grid.info.width),
                origin=[pos.x, pos.y], resolution=grid.info.resolution,
                map_sample_s=stamp(grid)-self.clock.start, target_count=count)

    def check(self):
        self.record_progress()
        if self.clock.start is not None and self.clock.elapsed() >= self.clock.budget:
            self.end('time_limit')
        if self.reason:
            raise StageEnded(self.reason)

    def stop_and_confirm(self):
        """Keep zero latched while awaiting even an in-flight goal acceptance."""
        node = self.node
        deadline = time.monotonic() + 6.
        next_zero = 0.
        still_since = last = None
        pending, handle = node.pending_goal, node.goal_handle
        result, cancel = node.action_result, node.cancel_request
        report = dict(action=node.action_name if pending or handle else None,
                      confirmed=False, action_terminal=None, stationary_s=0.)
        while time.monotonic() < deadline:
            if time.monotonic() >= next_zero:
                node.stop.publish(Twist())
                next_zero = time.monotonic() + .05
            rclpy.spin_once(node, timeout_sec=.02)
            if pending is not None and pending.done():
                handle, pending = pending.result(), None
                if not handle.accepted:
                    handle = None
            if handle is not None:
                if result is None:
                    result = handle.get_result_async()
                if not result.done() and cancel is None:
                    cancel = handle.cancel_goal_async()
                if result.done():
                    report['action_terminal'] = result.result().status
                    if report['action_terminal'] in (4, 5, 6):
                        handle = None
            if cancel is not None and cancel.done():
                report['cancel_return_code'] = cancel.result().return_code
            if node.odom is None:
                continue
            t, v = stamp(node.odom), node.odom.twist.twist
            if (t <= self.cutoff or not -.05 <= node.now()-t <= .25
                    or math.hypot(v.linear.x, v.linear.y) >= .02 or abs(v.angular.z) >= .03
                    or not all(math.isfinite(x) for x in (t, v.linear.x, v.linear.y, v.angular.z))):
                still_since = last = None
                continue
            if last is None or t < last or t-last > .2:
                still_since = t
            last = t
            report['stationary_s'] = t-still_since
            if (report['stationary_s'] >= .85 and pending is None and handle is None
                    and node.guard_detail.get('reason') == 'stage_stopped'
                    and node.guard_detail.get('applied_v_w') == [0., 0.]):
                report['confirmed'] = True
                break
        return report

    def finish(self, report, reason):
        self.end(reason)
        node = self.node
        start = self.clock.start
        elapsed = self.cutoff-start if start is not None else 0.
        if self.reason == 'time_limit':
            elapsed = self.clock.budget
        # The executor cannot spin between end() and pinning these references.
        # Incoming map/target callbacks replace messages and are gated by receiving().
        if start is not None:
            self._refresh_standby(elapsed)
        grid, targets, robots = node.grid, node.targets, self.fleet.snapshot(elapsed)
        report.update(status='failed', end_reason=self.reason, stage_elapsed_s=elapsed,
                      cutoff_sim_s=self.cutoff, target_count=len(targets))
        errors = []
        if not self.ready:
            errors.append('startup_failed')
        if reason == 'exception':
            errors.append('mission_exception')
        try:
            report['stop'] = self.stop_and_confirm()
        except Exception as exc:
            report['stop'] = {'confirmed': False, 'error': str(exc)}
        if not report['stop']['confirmed']:
            errors.append('stop_failed')
        if grid is None or start is None:
            errors.append('map_missing')
        else:
            try:
                package = publish_snapshot(node.output, grid, targets, robots, start=start,
                    elapsed=elapsed, reason=self.reason if self.ready and reason != 'exception' else 'exception',
                    stopped=report['stop']['confirmed'], axle_x=getattr(node,'axle_offset',AXLE_OFFSET_X),
                    base_frame=getattr(node,'base_frame','base_footprint'),
                    center_offset_x=node.config.get('center_offset_x',0.))
                report['status'] = package['status']
            except Exception as exc:
                errors.append('export_failed')
                report['export_error'] = str(exc)
        try:
            self.save_progress()
        except OSError as exc:
            report['diagnostic_error'] = str(exc)
        report['failures'] = errors
        node.transition(report['status'], end_reason=self.reason, cutoff_sim_s=self.cutoff,
                        stop=report['stop'], failures=errors, target_count=len(targets))
