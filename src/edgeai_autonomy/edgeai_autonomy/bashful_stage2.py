"""Bashful supervised single-robot Stage 2 rescue from a frozen Stage 1 handover."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
from PIL import Image
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt, label
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Float64
import yaml

from .bashful_mapping import (
    BASHFUL_BODY_M,
    LIDAR_POSE,
    SERVERS,
    configure_nav,
    verify_lidar_mount,
    planner_radius,
)
from .field_profile import FIELD_LINEAR_MAX_MPS, field_footprint
from .edge_io import http_json
from .mission import Mission
from .motion_safety import base_center_offset_x, base_center_xy, pose_from_base_center
from .stage1 import StageEnded, stamp


# On physical robots, base_link is the drive wheel axle (+0.13 m front, -0.29 m rear).
# The geometric base center is therefore at x = (0.13 - 0.29)/2 = -0.08 m in base_link.
BASHFUL_CENTER_OFFSET_X = base_center_offset_x(BASHFUL_BODY_M[0], BASHFUL_BODY_M[1])


def load_stage1_map(map_yaml_path: Path):
    meta = yaml.safe_load(map_yaml_path.read_text())
    pgm_path = (map_yaml_path.parent / meta['image']).resolve()
    img = np.array(Image.open(pgm_path))
    raw = np.flipud(img)
    grid = np.full(raw.shape, -1, dtype=int)
    grid[raw >= 250] = 0
    grid[raw <= 50] = 100
    return grid, float(meta['resolution']), (float(meta['origin'][0]), float(meta['origin'][1]))


def global_localize_scan(grid, resolution, origin, ranges, angle_min, angle_increment,
                         range_min, lidar_pose=(0., .09, 0.), clearance=0.18):
    """Find the true (x, y, yaw) on the frozen Stage 1 map from one 360° LiDAR scan.

    Uses coarse-to-fine correlative scan matching against the map wall distance
    transform so Stage 2 never relies on a stale initial pose if the robot was
    repositioned between Stage 1 and Stage 2.
    """
    h, w = grid.shape
    ox, oy = origin
    wall_dist = distance_transform_edt(grid < 65) * resolution
    free_dist = distance_transform_edt((grid >= 0) & (grid <= 25)) * resolution
    valid_cells = free_dist >= clearance

    arr = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(arr)) * angle_increment
    ok = np.isfinite(arr) & (arr >= max(range_min, 0.12)) & (arr <= 6.0)
    if int(ok.sum()) < 24:
        return None
    r_ok, a_ok = arr[ok], angles[ok]
    # Subsample up to 72 evenly spaced rays for fast vectorized matching.
    step = max(1, len(r_ok) // 72)
    r_sub, a_sub = r_ok[::step], a_ok[::step]
    dx_l, dy_l, yaw_l = lidar_pose
    # LiDAR endpoints in base_link frame
    lx = r_sub * np.cos(a_sub + yaw_l) + dx_l
    ly = r_sub * np.sin(a_sub + yaw_l) + dy_l

    def score_poses(xs, ys, yaws):
        # xs, ys: (M,), yaws: (K,) -> returns (K, M) mean truncated wall distance
        c = np.cos(yaws)[:, None]  # (K, 1)
        s = np.sin(yaws)[:, None]
        # Rotated scan endpoints: (K, N)
        rx = c * lx[None, :] - s * ly[None, :]
        ry = s * lx[None, :] + c * ly[None, :]
        best_cost = np.inf
        best_pose = None
        for ki, yaw in enumerate(yaws):
            px = xs[:, None] + rx[ki][None, :]  # (M, N)
            py = ys[:, None] + ry[ki][None, :]
            cols = np.floor((px - ox) / resolution).astype(int)
            rows = np.floor((py - oy) / resolution).astype(int)
            inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
            d = np.full(px.shape, 0.35, dtype=float)
            d[inside] = np.minimum(0.35, wall_dist[rows[inside], cols[inside]])
            costs = d.mean(axis=1)
            idx = int(np.argmin(costs))
            if costs[idx] < best_cost:
                best_cost = float(costs[idx])
                best_pose = (float(xs[idx]), float(ys[idx]), float(yaw))
        return best_pose, best_cost

    # Stage 1: coarse grid (stride 3 cells = 0.15 m, 10° yaw step)
    ys_idx, xs_idx = np.where(valid_cells)
    coarse_mask = (ys_idx % 3 == 0) & (xs_idx % 3 == 0)
    if not coarse_mask.any():
        coarse_mask = np.ones(len(xs_idx), dtype=bool)
    cxs = ox + (xs_idx[coarse_mask] + 0.5) * resolution
    cys = oy + (ys_idx[coarse_mask] + 0.5) * resolution
    cyaws = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    coarse_pose, coarse_cost = score_poses(cxs, cys, cyaws)
    if coarse_pose is None:
        return None

    # Stage 2: fine grid around coarse winner (±0.18 m at 0.03 m, ±12° at 2°)
    fx_vals = np.linspace(coarse_pose[0] - 0.18, coarse_pose[0] + 0.18, 13)
    fy_vals = np.linspace(coarse_pose[1] - 0.18, coarse_pose[1] + 0.18, 13)
    fxx, fyy = np.meshgrid(fx_vals, fy_vals)
    fxs, fys = fxx.ravel(), fyy.ravel()
    fc = np.floor((fxs - ox) / resolution).astype(int)
    fr = np.floor((fys - oy) / resolution).astype(int)
    ok_f = (fr >= 0) & (fr < h) & (fc >= 0) & (fc < w)
    ok_f[ok_f] = valid_cells[fr[ok_f], fc[ok_f]]
    if ok_f.any():
        fxs, fys = fxs[ok_f], fys[ok_f]
    fyaws = coarse_pose[2] + np.radians(np.linspace(-12., 12., 13))
    fine_pose, fine_cost = score_poses(fxs, fys, fyaws)
    fine_pose = (fine_pose[0], fine_pose[1],
                 math.atan2(math.sin(fine_pose[2]), math.cos(fine_pose[2])))
    return fine_pose, fine_cost


def refine_pose_with_scan(grid, resolution, origin, approx_pose, ranges, angle_min,
                          angle_increment, range_min, lidar_pose=(0., .09, 0.),
                          clearance=0.16, xy_window=0.35, yaw_window_deg=25.0):
    """Locally refine a surveyed/estimated initial pose against one live 360° LiDAR scan.

    Corrects ±35 cm tape-measure / SLAM-drift offsets and ±25° heading errors without
    risking 180° global flips in symmetric rooms.
    """
    h, w = grid.shape
    ox, oy = origin
    x0, y0, yaw0 = float(approx_pose[0]), float(approx_pose[1]), float(approx_pose[2])
    wall_dist = distance_transform_edt(grid < 65) * resolution
    free_dist = distance_transform_edt((grid >= 0) & (grid <= 25)) * resolution
    valid_cells = free_dist >= clearance

    arr = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(len(arr)) * angle_increment
    ok = np.isfinite(arr) & (arr >= max(range_min, 0.12)) & (arr <= 6.0)
    if int(ok.sum()) < 24:
        return (x0, y0, yaw0), None, None
    r_ok, a_ok = arr[ok], angles[ok]
    step = max(1, len(r_ok) // 90)
    r_sub, a_sub = r_ok[::step], a_ok[::step]
    dx_l, dy_l, yaw_l = lidar_pose
    lx = r_sub * np.cos(a_sub + yaw_l) + dx_l
    ly = r_sub * np.sin(a_sub + yaw_l) + dy_l

    def score_batch(xs, ys, yaws):
        c = np.cos(yaws)[:, None]
        s = np.sin(yaws)[:, None]
        rx = c * lx[None, :] - s * ly[None, :]
        ry = s * lx[None, :] + c * ly[None, :]
        best_cost = np.inf
        best_pose = None
        for ki, yw in enumerate(yaws):
            px = xs[:, None] + rx[ki][None, :]
            py = ys[:, None] + ry[ki][None, :]
            cols = np.floor((px - ox) / resolution).astype(int)
            rows = np.floor((py - oy) / resolution).astype(int)
            inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
            d = np.full(px.shape, 0.35, dtype=float)
            d[inside] = np.minimum(0.35, wall_dist[rows[inside], cols[inside]])
            costs = d.mean(axis=1)
            idx = int(np.argmin(costs))
            if costs[idx] < best_cost:
                best_cost = float(costs[idx])
                best_pose = (float(xs[idx]), float(ys[idx]), float(yw))
        return best_pose, best_cost

    _, approx_cost = score_batch(np.array([x0]), np.array([y0]), np.array([yaw0]))

    n_xy = max(5, int(round(2 * xy_window / 0.05)) + 1)
    cx_vals = np.linspace(x0 - xy_window, x0 + xy_window, n_xy)
    cy_vals = np.linspace(y0 - xy_window, y0 + xy_window, n_xy)
    cxx, cyy = np.meshgrid(cx_vals, cy_vals)
    cxs, cys = cxx.ravel(), cyy.ravel()
    cc = np.floor((cxs - ox) / resolution).astype(int)
    cr = np.floor((cys - oy) / resolution).astype(int)
    ok_c = (cr >= 0) & (cr < h) & (cc >= 0) & (cc < w)
    ok_c[ok_c] = valid_cells[cr[ok_c], cc[ok_c]]
    if not ok_c.any():
        return (x0, y0, yaw0), approx_cost, approx_cost
    cxs, cys = cxs[ok_c], cys[ok_c]
    n_yaw = max(5, int(round(2 * yaw_window_deg / 2.5)) + 1)
    cyaws = yaw0 + np.radians(np.linspace(-yaw_window_deg, yaw_window_deg, n_yaw))
    mid_pose, _ = score_batch(cxs, cys, cyaws)
    if mid_pose is None:
        return (x0, y0, yaw0), approx_cost, approx_cost

    fx_vals = np.linspace(mid_pose[0] - 0.075, mid_pose[0] + 0.075, 11)
    fy_vals = np.linspace(mid_pose[1] - 0.075, mid_pose[1] + 0.075, 11)
    fxx, fyy = np.meshgrid(fx_vals, fy_vals)
    fxs, fys = fxx.ravel(), fyy.ravel()
    fc = np.floor((fxs - ox) / resolution).astype(int)
    fr = np.floor((fys - oy) / resolution).astype(int)
    ok_f = (fr >= 0) & (fr < h) & (fc >= 0) & (fc < w)
    ok_f[ok_f] = valid_cells[fr[ok_f], fc[ok_f]]
    if ok_f.any():
        fxs, fys = fxs[ok_f], fys[ok_f]
    fyaws = mid_pose[2] + np.radians(np.linspace(-4., 4., 11))
    fine_pose, fine_cost = score_batch(fxs, fys, fyaws)
    if fine_pose is None or not (fine_cost <= 0.12 and fine_cost <= approx_cost - 0.004):
        return (x0, y0, yaw0), approx_cost, approx_cost
    refined = (fine_pose[0], fine_pose[1],
               math.atan2(math.sin(fine_pose[2]), math.cos(fine_pose[2])))
    return refined, fine_cost, approx_cost


def rescue_standoff_pose(grid, resolution, origin, start_xy, target, clearance=0.23,
                         slot='center', center_offset_x=BASHFUL_CENTER_OFFSET_X):
    """Find a reachable, collision-free stand-off pose facing the target marker.

    Rulebook Stage 2 §4.4 & Stage 3 §4.5 measure distance from the **robot base
    center** to the target reference position (<= 0.50 m Normal, <= 0.70 m Cooperative).
    `standoff` here is the exact base-center distance; the returned (gx, gy, yaw)
    is the corresponding `base_link` Nav2 goal verified for map clearance.
    """
    free = (grid >= 0) & (grid <= 25)
    dist_m = distance_transform_edt(free) * resolution
    h, w = grid.shape
    ox, oy = origin

    def to_rc(x, y):
        return int(math.floor((y - oy) / resolution)), int(math.floor((x - ox) / resolution))

    safe = dist_m >= clearance
    lbl, _ = label(safe)
    sr, sc = to_rc(*start_xy)
    start_lbl = 0
    if 0 <= sr < h and 0 <= sc < w and lbl[sr, sc] > 0:
        start_lbl = int(lbl[sr, sc])
    else:
        ys, xs = np.where(safe)
        if len(xs):
            idx = int(np.argmin((ox + (xs + 0.5) * resolution - start_xy[0]) ** 2
                                + (oy + (ys + 0.5) * resolution - start_xy[1]) ** 2))
            start_lbl = int(lbl[ys[idx], xs[idx]])

    tx, ty = float(target['position'][0]), float(target['position'][1])
    nx, ny = float(target['normal'][0]), float(target['normal'][1])
    norm = math.hypot(nx, ny)
    if norm < 1e-6:
        nx, ny = 1.0, 0.0
    else:
        nx, ny = nx / norm, ny / norm
    base_angle = math.atan2(ny, nx)

    if slot == 'left':
        standoffs = (0.54, 0.58, 0.50, 0.62)
        angles_deg = (44, 38, 50, 32, 24, 56, 18)
        pref_r, pref_a = 0.54, 44.0
    elif slot == 'right':
        standoffs = (0.54, 0.58, 0.50, 0.62)
        angles_deg = (-44, -38, -50, -32, -24, -56, -18)
        pref_r, pref_a = 0.54, -44.0
    else:
        # Base-center distances strictly within <= 0.50 m for Normal Rescue
        standoffs = (0.38, 0.41, 0.35, 0.44, 0.47)
        angles_deg = (0, 15, -15, 30, -30, 45, -45, 60, -60)
        pref_r, pref_a = 0.38, 0.0

    best = None
    for standoff in standoffs:
        for angle_deg in angles_deg:
            ang = base_angle + math.radians(angle_deg)
            # Base-center coordinates at exact horizontal distance `standoff`
            bc_x = tx + standoff * math.cos(ang)
            bc_y = ty + standoff * math.sin(ang)
            yaw = math.atan2(ty - bc_y, tx - bc_x)
            # Corresponding base_link goal for Nav2
            gx, gy, yaw = pose_from_base_center(bc_x, bc_y, yaw, center_offset_x)
            r, c = to_rc(gx, gy)
            if not (0 <= r < h and 0 <= c < w):
                continue
            if not safe[r, c]:
                continue
            if start_lbl and int(lbl[r, c]) != start_lbl:
                continue
            score = dist_m[r, c] - 0.25 * abs(standoff - pref_r) - 0.005 * abs(angle_deg - pref_a)
            if best is None or score > best[0]:
                best = (score, (gx, gy, yaw, float(dist_m[r, c]), standoff))
        max_ok = 0.58 if slot != 'center' else 0.44
        if best is not None and best[1][3] >= clearance + 0.03 and standoff <= max_ok:
            break
    return None if best is None else best[1]


def configure_stage2_nav(nav_yaml_path: Path, map_yaml_path: Path, turn_speed: float,
                         footprint, initial_pose, linear_speed=FIELD_LINEAR_MAX_MPS):
    cfg = configure_nav(nav_yaml_path, turn_speed, footprint, linear_speed)
    # velocity_guard already enforces the configured live LiDAR margin at 20 Hz;
    # keep local_costmap padding tight (0.01 m) so RPP does not freeze when
    # rotating out of normal 0.35 m corners.
    cfg['local_costmap']['local_costmap']['ros__parameters']['footprint_padding'] = 0.01
    cfg['controller_server']['ros__parameters']['FollowPath'].update(
        lookahead_dist=.35,
        rotate_to_heading_min_angle=1.2,
        max_allowed_time_to_collision_up_to_carrot=0.5,
    )
    cfg['controller_server']['ros__parameters']['general_goal_checker'].update(
        xy_goal_tolerance=.06, yaw_goal_tolerance=.25)
    cfg['map_server'] = {'ros__parameters': dict(
        use_sim_time=False,
        yaml_filename=str(map_yaml_path),
    )}
    cfg['amcl'] = {'ros__parameters': dict(
        use_sim_time=False,
        base_frame_id='base_link',
        odom_frame_id='odom',
        global_frame_id='map',
        scan_topic='/lidar/scan_filtered',
        robot_model_type='nav2_amcl::DifferentialMotionModel',
        set_initial_pose=True,
        always_reset_initial_pose=True,
        initial_pose=dict(
            x=float(initial_pose[0]),
            y=float(initial_pose[1]),
            z=0.0,
            yaw=float(initial_pose[2]),
        ),
        min_particles=500,
        max_particles=2000,
        update_min_d=0.05,
        update_min_a=0.10,
        transform_tolerance=0.5,
        laser_max_range=8.0,
        laser_min_range=0.12,
        max_beams=90,
        z_hit=0.8,
        z_rand=0.2,
    )}
    cfg['lifecycle_manager']['ros__parameters']['node_names'] = [
        'map_server', 'amcl', *[n for _, n in SERVERS]
    ]
    return cfg


class BashfulStage2Mission(Mission):
    def __init__(self, handover_dir: Path, targets, map_bundle, dwell_s: float,
                 slot: str = 'center', center_offset_x: float = BASHFUL_CENTER_OFFSET_X,
                 edge_url: str | None = None, robot_id: str = 'robot_1'):
        super().__init__()
        self.handover_dir = handover_dir
        self.rescue_targets = list(targets)
        self.map_grid, self.map_res, self.map_origin = map_bundle
        self.dwell_s = float(dwell_s)
        self.slot = slot
        self.center_offset_x = float(center_offset_x)
        self.edge_url = edge_url.rstrip('/') if edge_url else None
        self.robot_id = robot_id
        self.latest_rgb = None
        self.create_subscription(
            CompressedImage, '/realsense/color/image_raw/compressed',
            self._on_rgb, qos_profile_sensor_data)

    def _on_rgb(self, msg):
        self.latest_rgb = bytes(msg.data)

    def save_rescue_photo(self, target_id):
        data = self.latest_rgb
        if not data:
            return None
        ext = 'jpg' if data.startswith(b'\xff\xd8') else 'png' if data.startswith(b'\x89PNG') else None
        if ext is None:
            return None
        path = self.output / f'rescue_target_{target_id}.{ext}'
        path.write_bytes(data)
        return path.name

    def verify_ready(self):
        def readiness():
            odom = self.odom
            return dict(
                exclusive_velocity=self.count_publishers('/cmd_vel') == 1 and self.count_subscribers('/cmd_vel') == 1,
                stationary=odom is not None and abs(odom.twist.twist.linear.x) < .02 and abs(odom.twist.twist.angular.z) < .03,
                map_pose=self.position() is not None,
                odom_fresh=odom is not None and -.05 <= self.now() - stamp(odom) <= .30,
                guard_fresh=time.monotonic() - self.guard_received < 1.5,
                guard_locked=self.guard_detail.get('reason') == 'waiting_start',
                scan_valid=self.guard_detail.get('scan_valid') is True,
                scan_clear=(self.guard_detail.get('clearance_m') or 0.) > 0.,
            )
        try:
            self.wait(lambda: all(readiness().values()), 25., 'stage2 hardware/amcl preflight')
        except RuntimeError as error:
            failed = [k for k, ok in readiness().items() if not ok]
            raise RuntimeError(f'{error}. Failed: {failed}. Guard: {self.guard_detail}') from error
        verify_lidar_mount(self)
        self.transition('stage2_ready', pose=list(self.position()), guard=self.guard_detail)

    def run_rescue(self):
        self.start_pub.publish(Float64(data=self.now()))
        self.wait(lambda: self.stage.clock.start is not None, 5., 'stage2 start clock')
        self.transition('stage2_started', target_ids=[t['id'] for t in self.rescue_targets])
        remaining = list(self.rescue_targets)
        rescued = []
        failed = []

        try:
            while remaining:
                pose = self.position()
                if pose is None:
                    raise RuntimeError('Lost AMCL map pose during Stage 2')
                # Nearest target first
                remaining.sort(key=lambda t: math.hypot(
                    t['position'][0] - pose[0], t['position'][1] - pose[1]))
                target = remaining.pop(0)
                tid = target['id']
                standoff = rescue_standoff_pose(
                    self.map_grid, self.map_res, self.map_origin,
                    pose[:2], target, clearance=self.config['global_planner_radius_m'],
                    slot=self.slot, center_offset_x=self.center_offset_x)
                if standoff is None:
                    self.transition('rescue_unreachable', target_id=tid)
                    failed.append(dict(id=tid, reason='no_standoff_pose'))
                    continue
                gx, gy, gyaw, gclr, gdist = standoff
                self.transition('rescue_dispatch', target_id=tid,
                                goal_map=[gx, gy, gyaw], clearance_m=gclr, standoff_m=gdist)
                ok = self.navigate(gx, gy, gyaw, f'rescue_target_{tid}')
                retries = 0
                while not ok and retries < 2 and getattr(self, 'last_escape_succeeded', False):
                    retries += 1
                    # Avoid rapid back-to-back retries: pause cleanly before replanning.
                    cool_until = self.now() + 3.0
                    self.transition('rescue_retry_cooldown', target_id=tid, attempt=retries + 1, cooldown_s=3.0)
                    while self.now() < cool_until:
                        self.stop.publish(Twist())
                        self.tick()
                    ok = self.navigate(gx, gy, gyaw, f'rescue_target_{tid}')
                if not ok:
                    failed.append(dict(id=tid, reason='navigation_failed',
                                       last_result=self.last_action_result))
                    continue
                # Hold stationary for dwell_s in front of target
                self.stop.publish(Twist())
                dwell_start = self.now()
                self.transition('rescue_dwell_started', target_id=tid, dwell_s=self.dwell_s)
                while self.now() - dwell_start < self.dwell_s:
                    self.stop.publish(Twist())
                    self.tick()
                photo = self.save_rescue_photo(tid)
                final_pose = self.position()
                bc_xy = (list(base_center_xy(*final_pose, self.center_offset_x))
                         if final_pose else None)
                dist_err = (math.hypot(bc_xy[0] - target['position'][0],
                                       bc_xy[1] - target['position'][1])
                            if bc_xy else None)
                link_dist = (math.hypot(final_pose[0] - target['position'][0],
                                        final_pose[1] - target['position'][1])
                             if final_pose else None)
                rescued.append(dict(
                    id=tid,
                    completed_stage_s=self.stage.clock.elapsed(),
                    robot_pose_map=list(final_pose) if final_pose else None,
                    base_center_map=bc_xy,
                    target_position_map=target['position'],
                    standoff_actual_m=dist_err,
                    base_link_distance_m=link_dist,
                    dwell_s=self.dwell_s,
                    photo=photo,
                ))
                self.transition('rescue_completed', target_id=tid,
                                standoff_actual_m=dist_err, base_link_distance_m=link_dist, photo=photo)
        except StageEnded as ended:
            self.transition('stage2_ended_early', reason=ended.reason)
        finally:
            self.stop.publish(Twist())
            still_start = time.monotonic()
            while time.monotonic() - still_start < 0.9:
                self.stop.publish(Twist())
                self.tick()
            v = self.odom.twist.twist if self.odom is not None else None
            confirmed = bool(v is not None and abs(v.linear.x) < .02 and abs(v.angular.z) < .03)
            stop_info = dict(confirmed=confirmed, stationary_s=0.9 if confirmed else 0.0)
            summary = dict(
                status='completed' if len(rescued) == len(self.rescue_targets) else 'partial',
                elapsed_s=self.stage.clock.elapsed(),
                rescued=rescued,
                failed=failed,
                rescued_count=len(rescued),
                total_targets=len(self.rescue_targets),
                stop=stop_info,
                trajectory_map=self.trajectory,
            )
            (self.output / 'stage2_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
            self.transition('stage2_finished', status=summary['status'],
                            rescued_count=len(rescued), total_targets=len(self.rescue_targets),
                            stop=stop_info)
        return len(rescued) == len(self.rescue_targets)

    def _telemetry_dict(self, elapsed_s: float, status: str, task_id: str | None):
        pose = self.position()
        v = self.odom.twist.twist if self.odom is not None else None
        if pose is None or v is None:
            return dict(robot_id=self.robot_id, source='ros_amcl', status='unlocalized',
                        sample_s=elapsed_s, localized=False, frame_id='map')
        bc_x, bc_y = base_center_xy(*pose, self.center_offset_x)
        return dict(
            robot_id=self.robot_id, source='ros_amcl', status=status,
            sample_s=elapsed_s, localized=True,
            x_m=float(bc_x), y_m=float(bc_y), yaw_rad=float(pose[2]),
            linear_mps=float(math.hypot(v.linear.x, v.linear.y)),
            angular_radps=float(v.angular.z),
            task_id=task_id, frame_id='map',
        )

    def run_edge_rescue(self):
        """Drive physical robot under live R1 Edge Node Stage 2 / Stage 3 coordination."""
        self.start_pub.publish(Float64(data=self.now()))
        self.wait(lambda: self.stage.clock.start is not None, 5., 'stage2 start clock')
        self.transition('edge_rescue_started', edge_url=self.edge_url, robot_id=self.robot_id)
        active_assignment = None
        holding_assignment = None
        rescued = []
        pending_events = []
        try:
            while True:
                self.stage.check()
                elapsed = self.stage.clock.elapsed()
                v = self.odom.twist.twist if self.odom is not None else None
                stationary = bool(v is not None and abs(v.linear.x) < .02 and abs(v.angular.z) < .03)
                status = ('holding' if holding_assignment and stationary
                          else 'idle' if stationary else 'executing')
                resp = http_json(self.edge_url + '/robot/step', dict(
                    now_s=elapsed,
                    robot=self._telemetry_dict(elapsed, status, holding_assignment or active_assignment),
                    events=pending_events,
                ))
                pending_events = []
                if resp.get('stage_done'):
                    self.transition('edge_stage_completed', completed=resp.get('completed', []))
                    rescued = resp.get('completed', [])
                    break
                cmd = resp.get('command') or {}
                action = cmd.get('action', 'idle')
                assign_id = cmd.get('assignment_id')
                if action == 'idle' or action == 'stop':
                    active_assignment = None
                    holding_assignment = None
                    self.stop.publish(Twist())
                    self.tick()
                    time.sleep(0.08)
                    continue
                if action == 'hold' and assign_id:
                    holding_assignment = assign_id
                    active_assignment = assign_id
                    self.stop.publish(Twist())
                    self.tick()
                    time.sleep(0.08)
                    continue
                if action == 'navigate' and assign_id:
                    if holding_assignment == assign_id:
                        self.stop.publish(Twist())
                        self.tick()
                        time.sleep(0.08)
                        continue
                    active_assignment = assign_id
                    holding_assignment = None
                    # Navigate mandatory waypoints first (if Stage 3 specified any)
                    wps = cmd.get('waypoints') or []
                    nav_ok = True
                    for wi, wp in enumerate(wps):
                        cur = self.position()
                        wyaw = math.atan2(wp[1] - cur[1], wp[0] - cur[0]) if cur else 0.0
                        wx, wy, wyaw = pose_from_base_center(wp[0], wp[1], wyaw, self.center_offset_x)
                        if not self.navigate(wx, wy, wyaw, f'{assign_id}_wp{wi}'):
                            nav_ok = False
                            break
                        pending_events.append(dict(assignment_id=assign_id, robot_id=self.robot_id,
                                                   event='waypoint_reached', waypoint_index=wi))
                    if nav_ok:
                        bc_goal = cmd['goal_pose']  # [bc_x, bc_y, yaw] in map frame
                        gx, gy, gyaw = pose_from_base_center(
                            bc_goal[0], bc_goal[1], bc_goal[2], self.center_offset_x)
                        nav_ok = self.navigate(gx, gy, gyaw, f'edge_{assign_id}')
                    if nav_ok:
                        self.stop.publish(Twist())
                        holding_assignment = assign_id
                        pending_events.append(dict(assignment_id=assign_id, robot_id=self.robot_id, event='arrived'))
                    else:
                        self.stop.publish(Twist())
                        active_assignment = None
                        pending_events.append(dict(assignment_id=assign_id, robot_id=self.robot_id, event='nav_failed'))
        except StageEnded as ended:
            self.transition('edge_ended_early', reason=ended.reason)
        finally:
            self.stop.publish(Twist())
            still_start = time.monotonic()
            while time.monotonic() - still_start < 0.9:
                self.stop.publish(Twist())
                self.tick()
            summary = dict(
                mode='edge_coordinated',
                edge_url=self.edge_url,
                robot_id=self.robot_id,
                elapsed_s=self.stage.clock.elapsed(),
                completed=rescued,
                trajectory_map=self.trajectory,
            )
            (self.output / 'stage2_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--handover', required=True, type=Path, help='Stage 1 handover.json')
    parser.add_argument('--config-dir', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--initial-pose', nargs=3, type=float, default=None,
                        metavar=('X', 'Y', 'YAW'),
                        help='Initial pose in Stage 1 map frame (defaults to Stage 1 final pose)')
    parser.add_argument('--dwell', type=float, default=10.0, help='Rescue hold duration in seconds')
    parser.add_argument('--budget', type=float, default=180.0, help='Stage 2 time budget in seconds')
    parser.add_argument('--turn-speed', type=float, default=.80)
    parser.add_argument('--mode', choices=('normal', 'cooperative', 'all'), default='normal',
                        help='Target filter: normal (single), cooperative (dual), or all')
    parser.add_argument('--slot', choices=('center', 'left', 'right'), default='center',
                        help='Parking slot relative to marker normal (use left/right for dual rescue)')
    parser.add_argument('--edge-url', default=None,
                        help='Optional R1 Edge Coordinator URL (e.g. http://127.0.0.1:18995)')
    parser.add_argument('--robot-id', default='robot_1',
                        choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'),
                        help='Fleet robot ID when coordinated by R1 Edge Node')
    parser.add_argument('--field-link', type=Path)
    parser.add_argument('--refine-initial-pose', action='store_true',
                        help='Locally refine --initial-pose against live /lidar/scan before AMCL startup')
    parser.add_argument('--linear-speed', type=float, default=FIELD_LINEAR_MAX_MPS)
    args = parser.parse_args()
    if not (.05 <= args.linear_speed <= .30 and .12 <= args.turn_speed <= .90):
        parser.error('Invalid hardware speed limits')
    if args.field_link and (args.initial_pose is None or args.edge_url):
        parser.error('Field link requires a verified initial pose and owns the R1 connection')

    handover_path = args.handover.resolve()
    handover_dir = handover_path.parent
    handover = json.loads(handover_path.read_text())
    map_yaml = (handover_dir / handover['map']).resolve()
    targets_data = json.loads((handover_dir / handover['targets']).read_text())
    targets = targets_data.get('targets', [])
    if args.mode == 'normal':
        normal_ids = {1, 8}
        targets = [t for t in targets if t.get('type') == 'normal' or t.get('id') in normal_ids]
    elif args.mode == 'cooperative':
        coop_ids = {2, 10}
        targets = [t for t in targets if t.get('type') == 'cooperative' or t.get('id') in coop_ids]
    if not targets and not args.edge_url:
        raise RuntimeError(f'No matching targets (mode={args.mode}) found in Stage 1 handover')

    initial_pose = args.initial_pose
    if initial_pose is None:
        mission_path = handover_dir / 'mission.json'
        if mission_path.exists():
            traj = json.loads(mission_path.read_text()).get('trajectory_map', [])
            if traj:
                last = traj[-1]
                initial_pose = [float(last[1]), float(last[2]), float(last[3])]
    if initial_pose is None:
        initial_pose = [0.0, 0.0, 0.0]

    map_bundle = load_stage1_map(map_yaml)
    footprint = field_footprint()
    radius = planner_radius(footprint)

    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)

    mission_config = yaml.safe_load((args.config_dir / 'task1.yaml').read_text())
    mission_config.update(
        stage1=True, base_frame='base_link', axle_offset_m=0.,
        global_planner_radius_m=radius, exploration_clearance_m=radius,
        real_footprint=list(footprint),
        navigation_timeout_sim_seconds=45.,
        nav_stall_sim_seconds=6.,
        mission_timeout_sim_seconds=args.budget,
    )
    mission_yaml = args.output / 'mission.yaml'
    mission_yaml.write_text(yaml.safe_dump(mission_config))

    nav_yaml = args.output / 'navigation.yaml'
    children = []

    def launch(name, command, remaps=()):
        with (args.output / (name + '.log')).open('wb') as log:
            children.append(subprocess.Popen(
                [*command, '--ros-args', '--params-file', str(nav_yaml), *remaps],
                stdout=log, stderr=subprocess.STDOUT))

    def executable(pkg, name):
        return str(Path(get_package_prefix(pkg)) / 'lib' / pkg / name)

    rclpy.init(
        args=['--ros-args', '-p', 'simulation:=false', '-p', f'config:={mission_yaml}',
              '-p', f'output:={args.output}'],
        signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = None
    try:
        node = BashfulStage2Mission(
            handover_dir, targets, map_bundle, args.dwell, slot=args.slot,
            edge_url=args.edge_url, robot_id=args.robot_id)
        # If --initial-pose was not explicitly forced, globally localize on the
        # frozen Stage 1 map from a live 360° LiDAR scan before starting AMCL.
        if args.initial_pose is None:
            scan_holder = []
            sub = node.create_subscription(
                LaserScan, '/lidar/scan', lambda m: scan_holder.append(m), qos_profile_sensor_data)
            deadline = time.monotonic() + 8.0
            while not scan_holder and time.monotonic() < deadline:
                node.tick()
            node.destroy_subscription(sub)
            if not scan_holder:
                raise RuntimeError('No /lidar/scan received for Stage 2 global localization')
            s = scan_holder[-1]
            localized = global_localize_scan(
                map_bundle[0], map_bundle[1], map_bundle[2],
                s.ranges, s.angle_min, s.angle_increment, s.range_min,
                lidar_pose=tuple(LIDAR_POSE))
            if localized is None:
                raise RuntimeError('Global scan-to-map localization failed')
            (lx, ly, lyaw), residual = localized
            node.transition('global_localized', pose=[lx, ly, lyaw], mean_wall_residual_m=residual)
            if residual > 0.12:
                raise RuntimeError(
                    f'Global localization residual too high ({residual:.3f} m > 0.12 m); refusing to move')
            initial_pose = [lx, ly, lyaw]
        elif args.refine_initial_pose:
            scan_holder = []
            sub = node.create_subscription(
                LaserScan, '/lidar/scan', lambda m: scan_holder.append(m), qos_profile_sensor_data)
            deadline = time.monotonic() + 5.0
            while not scan_holder and time.monotonic() < deadline:
                node.tick()
            node.destroy_subscription(sub)
            if scan_holder:
                s = scan_holder[-1]
                refined, after_res, before_res = refine_pose_with_scan(
                    map_bundle[0], map_bundle[1], map_bundle[2], initial_pose,
                    s.ranges, s.angle_min, s.angle_increment, s.range_min,
                    lidar_pose=tuple(LIDAR_POSE))
                node.transition('initial_pose_refined', before=list(initial_pose),
                                after=list(refined), residual_before_m=before_res,
                                residual_after_m=after_res)
                initial_pose = list(refined)

        nav_cfg = configure_stage2_nav(
            args.config_dir / 'nav2.yaml', map_yaml, args.turn_speed, footprint, initial_pose, args.linear_speed)
        nav_cfg['velocity_guard']['ros__parameters']['stage_budget'] = args.budget
        nav_yaml.write_text(yaml.safe_dump(nav_cfg))
        until = time.monotonic() + 1.
        while time.monotonic() < until:
            node.tick()
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('A /cmd_vel publisher is already active')
        launch('guard', [sys.executable, '-c', 'from edgeai_autonomy.guard import main; main()'],
               ('-r', 'scan:=/lidar/scan', '-r', 'scan_filtered:=/lidar/scan_filtered'))
        launch('map_server', [executable('nav2_map_server', 'map_server')])
        launch('amcl', [executable('nav2_amcl', 'amcl')])
        for pkg, name in SERVERS:
            launch(name, [executable(pkg, name)], ('-r', 'cmd_vel:=cmd_vel_nav'))
        launch('lifecycle_manager',
               [executable('nav2_lifecycle_manager', 'lifecycle_manager')],
               ('-r', '__node:=lifecycle_manager'))

        previous_tick = node.tick

        def check_children():
            previous_tick()
            dead = [child for child in children if child.poll() is not None]
            if dead:
                raise RuntimeError(f'Stage 2 child process exited ({dead[0].returncode}). See logs.')

        node.tick = check_children
        Mission.wait_for_navigation(node)
        node.verify_ready()
        node.start_pub = node.create_publisher(
            Float64, '/stage1/start',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: node.stage.end('referee_stop'))
        if args.field_link:
            from .field_navigation import run_field
            raise SystemExit(0 if run_field(node, args.field_link) else 1)
        runner = node.run_edge_rescue if args.edge_url else node.run_rescue
        raise SystemExit(0 if runner() else 1)
    finally:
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
