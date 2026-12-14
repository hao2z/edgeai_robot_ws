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
    planner_radius,
)
from .mission import Mission
from .stage1 import StageEnded, stamp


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


def rescue_standoff_pose(grid, resolution, origin, start_xy, target, clearance=0.26, slot='center'):
    """Find a reachable, collision-free stand-off pose facing the target marker.

    slot='center' (default): Single Rescue (S5), tries 0.44..0.48 m (<= 0.5 m).
    slot='left' / 'right': Dual-robot Cooperative Rescue (C4, <= 0.7 m), offsets
    the two robots symmetrically by ±30° at ~0.56 m so they park side-by-side.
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
        standoffs = (0.38, 0.42, 0.35, 0.45, 0.50, 0.58)
        angles_deg = (0, 15, -15, 30, -30, 45, -45, 60, -60)
        pref_r, pref_a = 0.38, 0.0

    best = None
    for standoff in standoffs:
        for angle_deg in angles_deg:
            ang = base_angle + math.radians(angle_deg)
            cx = tx + standoff * math.cos(ang)
            cy = ty + standoff * math.sin(ang)
            r, c = to_rc(cx, cy)
            if not (0 <= r < h and 0 <= c < w):
                continue
            if not safe[r, c]:
                continue
            if start_lbl and int(lbl[r, c]) != start_lbl:
                continue
            yaw = math.atan2(ty - cy, tx - cx)
            score = dist_m[r, c] - 0.25 * abs(standoff - pref_r) - 0.005 * abs(angle_deg - pref_a)
            if best is None or score > best[0]:
                best = (score, (cx, cy, yaw, float(dist_m[r, c]), standoff))
        max_ok = 0.56 if slot != 'center' else 0.44
        if best is not None and best[1][3] >= clearance + 0.04 and standoff <= max_ok:
            break
    return None if best is None else best[1]


def configure_stage2_nav(nav_yaml_path: Path, map_yaml_path: Path, turn_speed: float,
                         footprint, initial_pose):
    cfg = configure_nav(nav_yaml_path, turn_speed, footprint)
    # velocity_guard already enforces the full 0.05 m live LiDAR margin at 20 Hz;
    # keep local_costmap padding tight (0.01 m) so RPP does not freeze when
    # rotating out of normal 0.35 m corners.
    cfg['local_costmap']['local_costmap']['ros__parameters']['footprint_padding'] = 0.01
    cfg['controller_server']['ros__parameters']['FollowPath'].update(
        desired_linear_vel=.25, lookahead_dist=.35,
        rotate_to_heading_min_angle=1.2,
        max_allowed_time_to_collision_up_to_carrot=0.5,
        min_approach_linear_velocity=.12, regulated_linear_scaling_min_speed=.12)
    cfg['velocity_guard']['ros__parameters']['max_linear'] = .25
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
    def __init__(self, handover_dir: Path, targets, map_bundle, dwell_s: float, slot: str = 'center'):
        super().__init__()
        self.handover_dir = handover_dir
        self.rescue_targets = list(targets)
        self.map_grid, self.map_res, self.map_origin = map_bundle
        self.dwell_s = float(dwell_s)
        self.slot = slot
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
                    slot=self.slot)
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
                dist_err = (math.hypot(final_pose[0] - target['position'][0],
                                       final_pose[1] - target['position'][1])
                            if final_pose else None)
                rescued.append(dict(
                    id=tid,
                    completed_stage_s=self.stage.clock.elapsed(),
                    robot_pose_map=list(final_pose) if final_pose else None,
                    target_position_map=target['position'],
                    standoff_actual_m=dist_err,
                    dwell_s=self.dwell_s,
                    photo=photo,
                ))
                self.transition('rescue_completed', target_id=tid,
                                standoff_actual_m=dist_err, photo=photo)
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
    args = parser.parse_args()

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
    if not targets:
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
    footprint = (*BASHFUL_BODY_M[:2], BASHFUL_BODY_M[2] / 2, .05)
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
        node = BashfulStage2Mission(handover_dir, targets, map_bundle, args.dwell, slot=args.slot)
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

        nav_cfg = configure_stage2_nav(
            args.config_dir / 'nav2.yaml', map_yaml, args.turn_speed, footprint, initial_pose)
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
        raise SystemExit(0 if node.run_rescue() else 1)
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
