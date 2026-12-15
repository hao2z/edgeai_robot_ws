"""Physical fleet protocol tests. No drivers, live agents, or motion."""
import io
import json
import math
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np
import pytest
from nav_msgs.msg import OccupancyGrid

from edgeai_autonomy.bashful_mapping import configure_nav
from edgeai_autonomy.bashful_stage2 import configure_stage2_nav
from edgeai_autonomy.console import Console
from edgeai_autonomy.edge_io import pack_stage1_bundle
from edgeai_autonomy.field_console import assignment
from edgeai_autonomy.field_profile import IDS, CENTER_X, standby_in_map, validate_profile
from edgeai_autonomy.motion_safety import pose_from_base_center
from edgeai_autonomy.stage_contract import RobotState
from edgeai_autonomy.task1_artifacts import publish_snapshot


def profile():
    return dict(starts={r:[10, 5+i, 90] for i,r in enumerate(IDS)},
                dictionary='DICT_4X4_50', size=.16, normal=[8], coop=[10],
                mapping=[.25,.8],rescue=[.2,.6])


def test_nonzero_rotated_field_and_axle_roundtrip():
    poses = standby_in_map(validate_profile(profile())['starts'], (1.08,-2,0))
    assert poses['robot_3'] == pytest.approx((3,-2,0))
    assert pose_from_base_center(*poses['robot_3'],CENTER_X) == pytest.approx((3.08,-2,0))
    rotated = standby_in_map(profile()['starts'], (1,-1.92,math.pi/2))
    assert rotated['robot_4'] == pytest.approx((1,1,math.pi/2))


@pytest.mark.parametrize('bad',[dict(normal=[10]),dict(normal=[50]),dict(size=float('nan')),
                                dict(rescue=[.31,.5]),dict(starts={r:[0,0,0] for r in IDS})])
def test_bad_profiles(bad):
    with pytest.raises(ValueError):
        validate_profile({**profile(),**bad})


def test_nav_limits_and_amcl():
    path = Path(__file__).parents[1]/'src/edgeai_autonomy/config/nav2.yaml'
    for cfg,v,w in [(configure_nav(path,.8),.25,.8),
                    (configure_stage2_nav(path,Path('map.yaml'),.6,None,[3,4,1],.2),.2,.6)]:
        guard = cfg['velocity_guard']['ros__parameters']
        follow = cfg['controller_server']['ros__parameters']['FollowPath']
        assert guard['max_linear'] == follow['desired_linear_vel'] == v
        assert guard['max_angular'] == follow['rotate_to_heading_angular_vel'] == w
    assert cfg['amcl']['ros__parameters']['initial_pose']['x'] == 3


def snapshot(folder):
    folder.mkdir()
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp.sec = 9
    grid.info.origin.orientation.w = 1.
    grid.info.resolution = .05
    grid.info.width = grid.info.height = 100
    cells = np.zeros((100,100),dtype=int)
    cells[[0,-1],:] = cells[:,[0,-1]] = 100
    grid.data = cells.ravel().tolist()
    targets = [dict(id=8,type='normal',frame_id='map',position=[4.,1.,.2],
                    normal=[-1.,0.,0.],quaternion_xyzw=[0.,0.,0.,1.],last_seen_sim_time=7.)]
    robots = [RobotState(r,'field','idle',9.,True,1.,1.+i,0.,0.,0.) for i,r in enumerate(IDS)]
    publish_snapshot(folder,grid,targets,robots,start=0.,elapsed=9.,stopped=True,
                     reason='reachable_viewpoints_exhausted',axle_x=0.)
    return pack_stage1_bundle(folder)


def peer(rid):
    return dict(id=rid,host=rid,session=rid,issues=[])


def start(c):
    c.action('mode',dict(mode='hardware'))
    assert c.view()['available'] == []
    for rid in IDS:
        c.action('robot',peer(rid))
    with pytest.raises(ValueError):
        c.action('start',dict(stage=1,profile=profile()))
    with patch('threading.Thread.start'):
        c.action('start',dict(stage=1,profile=profile(),hardware=True))
    with pytest.raises(ValueError):
        c.action('mode',dict(mode='simulation'))
    assert c.action('robot',peer(IDS[1])) == dict(stop=True)
    return c.action('robot',peer(IDS[0]))['run']


def test_real_bundle_and_stage_isolation(tmp_path):
    c = Console(tmp_path/'console')
    run = start(c)
    payload = snapshot(tmp_path/'robot')
    c.action('robot',dict(peer(IDS[0]),run=run,done=True,bundle=payload))
    assert c.field.locating
    c.field.finalize_stage1()
    c.field.complete()
    assert c.view()['available'] == [1,2]
    assert set(ZipFile(io.BytesIO(c.download(1))).namelist()) == {'map.pgm','map.yaml','robots.csv','targets.csv'}
    c.action('mode',dict(mode='simulation'))
    assert not c.view()['exports'] and not c.view().get('map')
    c.action('mode',dict(mode='hardware'))
    with patch('threading.Thread.start'):
        c.action('start',dict(stage=2,hardware=True))
    assert not c.field.commands and not c.field.trails
    for i,r in enumerate(IDS):
        cmd = c.action('robot',peer(r))
        assert cmd['initial'] == [1.,1.+i,0.] and cmd['bundle']==c.field.package
    c.field.peers[IDS[0]]['at'] -= 3
    c.action('robot',dict(peer(IDS[0]),session='replacement'))
    assert c.field.closing and c.action('robot',dict(peer(IDS[1]),run=c.field.run))['stop']
    json.dumps(c.view(),allow_nan=False)


def test_tampering_blocks_handover(tmp_path):
    c = Console(tmp_path/'console')
    run = start(c)
    payload = snapshot(tmp_path/'robot')
    payload['files']['robots.csv'] = 'YQ=='
    c.action('robot',dict(peer(IDS[0]),run=run,done=True,bundle=payload))
    assert c.field.locating
    c.field.finalize_stage1()
    c.field.complete()
    assert c.view()['result']['status']=='failed' and 2 not in c.view()['available']


def test_release_only_after_headway_or_same_job_dock():
    slot = dict(pose=[1,2,0],approach=[1,3,0])
    jobs = [dict(assignment_id='a',robots=IDS[:2],slots=[slot,slot],waypoints=[],
                 release_headway_s=8,assigned_s=1.)]
    states = {IDS[0]:dict(task_id='previous',status='holding')}
    assert not assignment(jobs,IDS[1],states,4.)
    assert assignment(jobs,IDS[1],states,9.)['assignment_id']=='a'
    states[IDS[0]]['task_id']='a'
    assert assignment(jobs,IDS[1],states,3.)['goal_pose']==slot['pose']


def test_connect_fleet_domains_and_feedback_bridge():
    import importlib.util
    from types import SimpleNamespace
    spec = importlib.util.spec_from_file_location(
        'connect_fleet', Path(__file__).parents[1] / 'scripts/connect_fleet.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    resolved = mod.hosts([
        'bashful@192.168.137.254',
        'grumpy@192.168.137.228',
        'happy-wheels@192.168.137.210',
        'dopey@192.168.137.211',
    ])
    assert [d for _, d in resolved] == ['0', '5', '2', '3']
    assert mod.hosts(['bashful@192.168.137.254']) == [resolved[0]]
    assert mod.hosts(['', 'grumpy@192.168.137.228', '', 'dopey@192.168.137.211']) == [
        None, resolved[1], None, resolved[3]]
    with pytest.raises(ValueError):
        mod.hosts(['', '', '', ''])

    custom = mod.hosts([f'robot@10.0.0.{i}' for i in range(1, 5)])
    assert len({d for _, d in custom}) == 4

    with pytest.raises(ValueError):
        mod.hosts(['bashful@10.0.0.1:2', 'grumpy@10.0.0.2:2', 'happy@10.0.0.3:4', 'dopey@10.0.0.4:5'])

    script = mod.remote(
        2, '5', 'run123',
        SimpleNamespace(drivers=True, restart_drivers=True, dependencies=False),
        1024,
    )
    assert 'export ROS_DOMAIN_ID="5"' in script
    assert 'bridge="$work/feedback_bridge"' in script
    assert 'from edgeai_autonomy.bashful_velocity_adapter import main' in script
    assert 'pixi_ws' in script
    assert 'env ROS_DOMAIN_ID="5"' in script


def test_refine_pose_with_scan_on_real_lab_map():
    from edgeai_autonomy.bashful_stage2 import LIDAR_POSE, load_stage1_map, refine_pose_with_scan
    lab_yaml = Path(__file__).parents[1] / 'artifacts/bashful_stage1_20261213_184057/map.yaml'
    if not lab_yaml.is_file():
        pytest.skip('Real lab Stage 1 artifact not present')
    grid, res, origin = load_stage1_map(lab_yaml)
    true_pose = (0.55, 0.55, 0.35)
    # Synthesize a 180-ray 360-deg LiDAR scan from true_pose against occupied cells (grid >= 65)
    angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
    dx_l, dy_l, yaw_l = LIDAR_POSE
    sx = true_pose[0] + math.cos(true_pose[2]) * dx_l - math.sin(true_pose[2]) * dy_l
    sy = true_pose[1] + math.sin(true_pose[2]) * dx_l + math.cos(true_pose[2]) * dy_l
    h, w = grid.shape
    ranges = []
    for a in angles:
        world_a = true_pose[2] + yaw_l + float(a)
        ca, sa = math.cos(world_a), math.sin(world_a)
        hit = 6.5
        for d in np.arange(0.14, 5.5, 0.02):
            col = int(math.floor((sx + d * ca - origin[0]) / res))
            row = int(math.floor((sy + d * sa - origin[1]) / res))
            if not (0 <= row < h and 0 <= col < w):
                break
            if grid[row, col] >= 65:
                hit = float(d)
                break
        ranges.append(hit)

    perturbed = (true_pose[0] + 0.19, true_pose[1] - 0.16, true_pose[2] - math.radians(14.0))
    refined, after_res, before_res = refine_pose_with_scan(
        grid, res, origin, perturbed, ranges, -math.pi, float(2 * math.pi / 180), 0.12,
        lidar_pose=tuple(LIDAR_POSE),
    )
    assert after_res < before_res and after_res <= 0.06
    assert math.dist(refined[:2], true_pose[:2]) <= 0.06
    assert abs(math.remainder(refined[2] - true_pose[2], math.tau)) <= math.radians(3.5)


@pytest.mark.parametrize('roster', [IDS[:2], IDS[1:], IDS])
def test_end_to_end_real_lab_map_stage1_stage2_stage3(tmp_path, roster):
    import shutil
    from edgeai_autonomy.console import FILES
    from edgeai_autonomy.edge_io import load_handover_portable
    from edgeai_autonomy.stage2_policy import ParkingPlanner

    lab_dir = Path(__file__).parents[1] / 'artifacts/bashful_stage1_20261213_184057'
    if not (lab_dir / 'handover.json').is_file():
        pytest.skip('Real lab Stage 1 artifact not present')

    mapper = roster[0]
    # Prepare a real-lab handover bundle with ID 8 = normal, ID 10 = cooperative
    work_s1 = tmp_path / 'lab_s1'
    shutil.copytree(lab_dir, work_s1)
    b0 = load_handover_portable(work_s1)
    pl0 = ParkingPlanner(b0, planner_radius=0.22)
    free_pts = np.argwhere(pl0.free)
    starts_xy = []
    for r, col in free_pts:
        xy = (float(pl0.x[r, col]), float(pl0.y[r, col]))
        if (all(math.dist(xy, prev) > 0.65 for prev in starts_xy)
                and all(math.dist(xy, t['position'][:2]) > 0.95 for t in b0['targets'])):
            starts_xy.append(xy)
            if len(starts_xy) == 4:
                break
    assert len(starts_xy) == 4

    grid_msg = OccupancyGrid()
    grid_msg.header.frame_id = 'map'
    grid_msg.header.stamp.sec = 42
    grid_msg.info.origin.position.x = float(b0['origin'][0])
    grid_msg.info.origin.position.y = float(b0['origin'][1])
    grid_msg.info.origin.orientation.w = 1.0
    grid_msg.info.resolution = float(b0['resolution'])
    grid_msg.info.height, grid_msg.info.width = b0['map_data'].shape
    grid_msg.data = b0['map_data'].astype(int).ravel().tolist()

    targets = json.loads((work_s1 / 'targets.json').read_text())['targets']
    for t in targets:
        t['last_seen_sim_time'] = 30.0
    targets[0]['type'] = 'normal'       # ID 8
    targets[1]['type'] = 'cooperative'  # ID 10 (90-deg rotated corner marker)
    robots = [
        RobotState(mapper, 'ros_tf_odom', 'idle', 42.0, True, x, y, 0.0, 0.0, 0.0)
        if IDS[i] == mapper else RobotState(IDS[i], 'no_telemetry')
        for i, (x, y) in enumerate(starts_xy)
    ]
    out_s1 = tmp_path / 'signed_lab_s1'
    out_s1.mkdir()
    publish_snapshot(out_s1, grid_msg, targets, robots, start=0.0, elapsed=42.0,
                     stopped=True, reason='reachable_viewpoints_exhausted', axle_x=0.0)
    bundle_payload = pack_stage1_bundle(out_s1)

    c = Console(tmp_path / 'console')
    c.action('mode', dict(mode='hardware'))
    for i, rid in enumerate(roster):
        c.action('robot', dict(id=rid, host=rid, session=rid, domain=i, issues=[], camera_ready=rid == mapper))

    prof = dict(
        starts={rid: [starts_xy[i][0], starts_xy[i][1], 0.0] for i, rid in enumerate(IDS)},
        dictionary='DICT_4X4_50', size=0.16, normal=[8], coop=[10],
        mapping=[0.25, 0.80], rescue=[0.20, 0.60],
    )
    with patch('threading.Thread.start'):
        c.action('start', dict(stage=1, profile=prof, hardware=True))
    s1_run = c.action('robot', dict(id=mapper, host=mapper, session=mapper, domain=0, issues=[], camera_ready=True))['run']
    c.action('robot', dict(id=mapper, host=mapper, session=mapper, domain=0, issues=[], camera_ready=True,
                           run=s1_run, done=True, bundle=bundle_payload))
    for rid in roster[1:]:
        data = peer(rid)
        assert c.action('robot', data)['locate']['run'] == s1_run
        x, y = starts_xy[IDS.index(rid)]
        c.action('robot', dict(data, located=dict(run=s1_run, pose=[x,y,0.], residual=.03)))
    c.field.finalize_stage1()
    c.field.complete()
    assert c.view()['result']['status'] == 'passed'
    assert c.view()['available'] == [1, 2]

    # --- Stage 2 on the real lab map (verifying 0.22 m planner radius & corner co-op slots) ---
    with patch('threading.Thread.start'):
        c.action('start', dict(stage=2, hardware=True))
    assert c.field.edge.stage2.planner.radius == pytest.approx(0.22)
    s2_run = c.field.run
    current_poses = {rid: [starts_xy[i][0], starts_xy[i][1], 0.0] for i, rid in enumerate(IDS)}
    holding = {}
    sim_t = 0.0
    for step_idx in range(90):
        sim_t = round(0.5 * (step_idx + 1), 2)
        c.field.elapsed = sim_t
        c.field.started = __import__('time').monotonic() - sim_t
        for i, rid in enumerate(roster):
            cmd = c.field.commands.get(rid) or {}
            aid = cmd.get('assignment_id')
            ev = None
            if aid and holding.get(rid) != aid:
                current_poses[rid] = list(cmd['goal_pose'])
                holding[rid] = aid
                ev = dict(assignment_id=aid, robot_id=rid, event='arrived')
            status = 'holding' if aid and holding.get(rid) == aid else 'idle'
            state_dict = dict(
                robot_id=rid, source='ros_amcl', status=status, sample_s=sim_t,
                localized=True, x_m=current_poses[rid][0], y_m=current_poses[rid][1],
                yaw_rad=current_poses[rid][2], linear_mps=0.0, angular_radps=0.0,
                task_id=aid, frame_id='map',
            )
            c.action('robot', dict(id=rid, host=rid, session=rid, domain=i, issues=[],
                                   run=s2_run, robot=state_dict, age=0.02, event=ev))
            c.field.states[rid]['sample_s'] = sim_t
        tick = c.field.edge.step_stage2(dict(
            now_s=sim_t, robots=list(c.field.states.values()), events=c.field.events))
        c.field.events = []
        c.field.tick = tick
        c.field.commands = {rid: assignment(tick['active'], rid, c.field.states, sim_t) for rid in roster}
        if tick['all_completed']:
            c.field.stop()
            break
    assert c.field.tick.get('all_completed') is True
    for i, rid in enumerate(roster):
        c.action('robot', dict(id=rid, host=rid, session=rid, domain=i, issues=[],
                               run=s2_run, done=True))
    c.field.complete()
    assert c.view()['result']['status'] == 'passed'
    assert 3 in c.view()['available']
    assert set(ZipFile(io.BytesIO(c.download(2))).namelist()) == set(FILES[2])

    # --- Stage 3 on the real lab map with mandatory waypoint + target S1 ---
    class FakeLLM:
        def interpret(self, english, context):
            return dict(op='create', task='s3-1', target='S1', count=1, waypoints=[[0.55, 0.55]])

    c.field.edge._injected_interpreter = FakeLLM()
    with patch('threading.Thread.start'):
        res = c.action('instruct', dict(
            english='Send one robot via (0.55, 0.55) to S1.', hardware=True))
    assert res['status'] == 'accepted'
    s3_run = c.field.run
    wp_done = set()
    holding.clear()
    for step_idx in range(60):
        sim_t = round(0.5 * (step_idx + 1), 2)
        c.field.elapsed = sim_t
        c.field.started = __import__('time').monotonic() - sim_t
        for i, rid in enumerate(roster):
            cmd = c.field.commands.get(rid) or {}
            aid = cmd.get('assignment_id')
            ev = None
            if aid and (rid, aid) not in wp_done and cmd.get('waypoints'):
                wp_done.add((rid, aid))
                ev = dict(assignment_id=aid, robot_id=rid, event='waypoint_reached', waypoint_index=0)
            elif aid and holding.get(rid) != aid:
                current_poses[rid] = list(cmd['goal_pose'])
                holding[rid] = aid
                ev = dict(assignment_id=aid, robot_id=rid, event='arrived')
            status = 'holding' if aid and holding.get(rid) == aid else 'idle'
            state_dict = dict(
                robot_id=rid, source='ros_amcl', status=status, sample_s=sim_t,
                localized=True, x_m=current_poses[rid][0], y_m=current_poses[rid][1],
                yaw_rad=current_poses[rid][2], linear_mps=0.0, angular_radps=0.0,
                task_id=aid, frame_id='map',
            )
            c.action('robot', dict(id=rid, host=rid, session=rid, domain=i, issues=[],
                                   run=s3_run, robot=state_dict, age=0.02, event=ev))
            c.field.states[rid]['sample_s'] = sim_t
        tick = c.field.edge.step_stage3(dict(
            now_s=sim_t, robots=list(c.field.states.values()), events=c.field.events))
        c.field.events = []
        c.field.tick = tick
        c.field.commands = {rid: assignment(tick['active'], rid, c.field.states, sim_t) for rid in roster}
        if c.field.can_finish():
            c.action('finish', dict(hardware=True))
            break
    assert c.field.closing is True
    for i, rid in enumerate(roster):
        c.action('robot', dict(id=rid, host=rid, session=rid, domain=i, issues=[],
                               run=s3_run, done=True))
    c.field.complete()
    assert c.view()['result']['status'] == 'passed'
    assert set(ZipFile(io.BytesIO(c.download(3))).namelist()) == set(FILES[3])


def test_standby_self_localisation_patches_signed_bundle(tmp_path):
    from edgeai_autonomy.edge_io import unpack_stage1_bundle
    from edgeai_autonomy.field_locate import patch_bundle
    payload = snapshot(tmp_path/'robot')
    poses = {IDS[1]: [.5, .5, 0.], IDS[2]: [1.5, .5, 1.], IDS[3]: [2.5, .5, -1.]}
    bundle = unpack_stage1_bundle(patch_bundle(payload, poses), tmp_path/'r1')
    by_id = {r.robot_id: r for r in bundle['robots']}
    assert by_id[IDS[2]].source == 'scan_localization' and by_id[IDS[2]].x_m == 1.5
    assert by_id[IDS[0]].source != 'scan_localization'
    assert bundle['manifest']['standby_localization']['method'] == 'lidar_scan_to_frozen_map'
    # The first parked robot's chassis area is no longer a wall.
    r, col = int((.5-bundle['origin'][1])/bundle['resolution']), int((.5-bundle['origin'][0])/bundle['resolution'])
    assert bundle['map_data'][r, col] == 0


def test_field_rescue_keeps_eight_cm_margin_without_heading_constraint():
    from edgeai_autonomy.field_navigation import in_field_rescue_region

    target = dict(kind='normal', x_m=0., y_m=0.)
    assert in_field_rescue_region((.41, 0., 2.9), target, [])
    assert not in_field_rescue_region((.43, 0., 0.), target, [])
    target['kind'] = 'cooperative'
    assert in_field_rescue_region((.61, 0., 2.9), target, [])
    assert not in_field_rescue_region((.63, 0., 0.), target, [])
    assert not in_field_rescue_region((.61, 0., 2.9), target,
                                      [dict(pose=(.4, 0., 0.), holding=True)])


def test_field_target_count_is_independent_of_catalogue():
    data = dict(profile(), normal=[1, 8], coop=[2, 10])
    assert validate_profile(data)['target_count'] == 2
    assert validate_profile(dict(data, target_count=3))['target_count'] == 3
    for invalid in [0, 5, True, 1.5]:
        with pytest.raises(ValueError):
            validate_profile(dict(data, target_count=invalid))
