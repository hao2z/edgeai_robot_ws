import csv
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np

from edgeai_autonomy.bashful_stage2 import BASHFUL_CENTER_OFFSET_X, rescue_standoff_pose
from edgeai_autonomy.edge_io import http_json, pack_stage1_bundle, parse_map_yaml, read_pgm
from edgeai_autonomy.edge_llm import EdgeLLMInterpreter, extract_json_object
from edgeai_autonomy.edge_service import EdgeCoordinatorRuntime, start_server_in_thread
from edgeai_autonomy.motion_safety import base_center_xy, pose_from_base_center
from edgeai_autonomy.stage1 import StageOne
from edgeai_autonomy.stage2_policy import ParkingPlanner, SharedHold
from edgeai_autonomy.stage3 import DynamicStage3Engine, build_target_aliases
from edgeai_autonomy.stage_contract import RobotState, Target


class FakeLiveLLM:
    is_live_llm = True

    def __init__(self, mapping):
        self.mapping = mapping
        self.validator = None
        self.last_meta = dict(model='edgeai-qwen3', latency_s=0.82)

    def interpret(self, english_text, mission_snapshot):
        out = self.mapping[english_text]
        if callable(out):
            out = out(mission_snapshot)
        if self.validator is not None:
            self.validator(out)
        return out


class BaseCenterTests(unittest.TestCase):
    def test_bashful_base_center_offset_and_standoff(self):
        self.assertAlmostEqual(BASHFUL_CENTER_OFFSET_X, -0.08, places=6)
        cx, cy = base_center_xy(1.0, 2.0, 0.0, BASHFUL_CENTER_OFFSET_X)
        self.assertAlmostEqual(cx, 0.92, places=6)
        self.assertAlmostEqual(cy, 2.0, places=6)
        bx, by, byaw = pose_from_base_center(cx, cy, 0.0, BASHFUL_CENTER_OFFSET_X)
        self.assertAlmostEqual(bx, 1.0, places=6)
        self.assertAlmostEqual(by, 2.0, places=6)
        self.assertAlmostEqual(byaw, 0.0, places=6)

        grid = np.zeros((80, 80), dtype=int)
        grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
        target = dict(id=8, type='normal', position=[0.05, 2.0, 0.2], normal=[1.0, 0.0, 0.0])
        res = rescue_standoff_pose(grid, 0.05, (0.0, 0.0), (2.0, 2.0), target, clearance=0.23, slot='center')
        self.assertIsNotNone(res)
        gx, gy, gyaw, clr, standoff = res
        bc_x, bc_y = base_center_xy(gx, gy, gyaw, BASHFUL_CENTER_OFFSET_X)
        bc_dist = math.hypot(bc_x - target['position'][0], bc_y - target['position'][1])
        self.assertAlmostEqual(bc_dist, standoff, places=5)
        self.assertLessEqual(bc_dist, 0.50)
        self.assertGreaterEqual(clr, 0.23)

        for slot in ('left', 'right'):
            cres = rescue_standoff_pose(grid, 0.05, (0.0, 0.0), (2.0, 2.0), target, clearance=0.23, slot=slot)
            self.assertIsNotNone(cres)
            cgx, cgy, cgyaw, _, cstand = cres
            cbc_x, cbc_y = base_center_xy(cgx, cgy, cgyaw, BASHFUL_CENTER_OFFSET_X)
            self.assertLessEqual(math.hypot(cbc_x - target['position'][0], cbc_y - target['position'][1]), 0.70)
            self.assertAlmostEqual(cstand, math.hypot(cbc_x - target['position'][0], cbc_y - target['position'][1]), places=5)

    def test_shared_hold_uses_base_center_offset(self):
        target = Target('marker_8', 8, 'normal', 0.0, 0.0, 1)
        hold = SharedHold(target, center_offset_x=-0.08)
        # Facing (0, 0) from +x means yaw = pi, so base_center is at x + 0.08!
        # base_link at x = 0.45 -> base_center at x = 0.53 > 0.50 -> must NOT qualify!
        for i in range(110):
            t = i * 0.1
            s = RobotState('robot_1', 'test', 'holding', t, True, 0.45, 0.0, math.pi, 0.0, 0.0, 'a')
            self.assertFalse(hold.update(t, 'a', [s]))
        # base_link at x = 0.38 -> base_center at x = 0.46 <= 0.50 -> qualifies after 10.0 s!
        for i in range(101):
            t = 12.0 + i * 0.1
            s = RobotState('robot_1', 'test', 'holding', t, True, 0.38, 0.0, math.pi, 0.0, 0.0, 'a')
            done = hold.update(t, 'a', [s])
            self.assertEqual(done, i == 100)


class Stage1FourRobotAndEdgeSyncTests(unittest.TestCase):
    def test_stage1_standby_poses_and_r1_upload(self):
        with tempfile.TemporaryDirectory() as tmp1, tempfile.TemporaryDirectory() as tmp_r1:
            out_dir = Path(tmp1)
            grid = OccupancyGrid()
            grid.header.frame_id = 'map'
            grid.header.stamp.sec = 8
            grid.info.origin.orientation.w = 1.0
            grid.info.resolution = 0.05
            grid.info.width = grid.info.height = 40
            cells = np.zeros((40, 40), dtype=int)
            cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
            grid.data = cells.ravel().tolist()

            targets = [
                dict(id=1, type='normal', frame_id='map', position=[0.1, 1.0, 0.2],
                     normal=[1., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.], last_seen_sim_time=7.),
                dict(id=2, type='cooperative', frame_id='map', position=[1.0, 0.1, 0.2],
                     normal=[0., 1., 0.], quaternion_xyzw=[0., 0., 0., 1.], last_seen_sim_time=7.),
            ]
            odom = Odometry()
            odom.header.stamp.sec = 8
            cfg = dict(
                mission_timeout_sim_seconds=20.0,
                robot_id='robot_1',
                standby_robot_poses=dict(
                    robot_2=[0.5, 0.5, 0.0],
                    robot_3=[1.0, 0.5, 0.0],
                    robot_4=[1.5, 0.5, 0.0],
                ),
            )
            node = NS(config=cfg, create_subscription=Mock(), create_publisher=Mock(),
                      now=lambda: 8.5, stop=Mock(), transition=Mock(),
                      grid=grid, targets=targets, output=out_dir, odom=odom, pose_stamp=8.0)
            stage = StageOne(node)
            node.stage = stage
            stage.clock.now = lambda: node.now()
            stage.clock.begin(0.0)
            stage.ready = True
            stage.sample((0.6, 1.2, 0.5))
            stage.stop_and_confirm = Mock(return_value={'confirmed': True})
            report = {}
            stage.finish(report, 'reachable_viewpoints_exhausted')
            self.assertEqual(report['status'], 'completed')

            # Verify all 4 robots are localized in robots.csv
            with (out_dir / 'robots.csv').open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 4)
            self.assertTrue(all(r['localized'] == 'True' for r in rows))

            # Verify portable YAML (both PyYAML and no-PyYAML fallback!) & PGM readers
            meta = parse_map_yaml((out_dir / 'map.yaml').read_text(), allow_pyyaml=False)
            self.assertEqual(meta['image'], 'map.pgm')
            self.assertEqual(len(meta['origin']), 3)
            pgm = read_pgm(out_dir / 'map.pgm')
            self.assertEqual(pgm.shape, (40, 40))

            runtime = EdgeCoordinatorRuntime(Path(tmp_r1))
            server, url = start_server_in_thread(runtime)
            try:
                resp = http_json(url + '/stage1/upload', pack_stage1_bundle(out_dir))
                self.assertTrue(resp['ok'])
                self.assertEqual(resp['target_count'], 2)
                self.assertTrue((Path(tmp_r1) / 'stage1_snapshot' / 'handover.json').is_file())
                self.assertTrue((Path(tmp_r1) / 'stage1_snapshot' / 'targets.csv').is_file())
                self.assertTrue((Path(tmp_r1) / 'stage1_snapshot' / 'robots.csv').is_file())
            finally:
                server.shutdown()
                server.server_close()


class EdgeStage2AndStage3Tests(unittest.TestCase):
    def _make_arena_bundle(self):
        grid = np.zeros((100, 100), dtype=int)
        grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
        targets = [
            dict(id=1, type='normal', frame_id='map', position=[0.10, 2.50, 0.2],
                 normal=[1., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.]),
            dict(id=2, type='cooperative', frame_id='map', position=[2.50, 0.10, 0.2],
                 normal=[0., 1., 0.], quaternion_xyzw=[0., 0., 0., 1.]),
        ]
        return dict(map_data=grid, resolution=0.05, origin=[0.0, 0.0, 0.0],
                    robots=None, targets=targets, manifest={'schema_version': 1})

    def test_only_the_followers_planner_uses_reserved_slot(self):
        from builtin_interfaces.msg import Time
        from edgeai_autonomy.stage2_rescue import EdgeStage2Rescue
        node = EdgeStage2Rescue.__new__(EdgeStage2Rescue)
        node.peer_publishers = [Mock() for _ in range(4)]
        node.planning_scans = [Mock() for _ in range(4)]
        node.leader_slots = {0: (1, (3., 0., 0.))}
        positions = [dict(x=x, y=y, yaw=0.) for x, y in ((0.,0.), (1.,0.), (0.,3.), (0.,-3.))]
        node.publish_peers(positions, Time())
        for i in range(4):
            actual = node.peer_publishers[i].publish.call_args.args[0]
            planned = node.planning_scans[i].publish.call_args.args[0]
            if i == 0:
                self.assertLess(min(actual.ranges), 1.)
                self.assertGreater(min(planned.ranges), 2.)
            else:
                self.assertEqual(actual.ranges, planned.ranges)
        self.assertEqual(positions[1]['x'], 1.)

    def test_opening_corridor_releases_long_cooperative_trip(self):
        from edgeai_autonomy.edge_service import EdgeStage2Engine
        from edgeai_autonomy.stage2_policy import Plan, Slot
        engine = EdgeStage2Engine(self._make_arena_bundle())
        states = [RobotState(f'robot_{i}', 'sim', 'idle', 0., True, i, 2., 0., 0., 0.)
                  for i in range(1, 5)]
        normal = Plan(engine.targets[0], (0,), (Slot((.5, 2., 0.), (1., 2., 0.)),), 2.)
        pair = Plan(engine.targets[1], (3, 2), tuple(Slot((x,.5,0.), (x,1.,0.))
                                                     for x in (2., 2.7)), 9.9)
        engine.planner.plans = Mock(side_effect=[[normal], [pair]])
        self.assertEqual(engine.step(0., states)['dispatched'][0]['robots'], ['robot_1'])
        self.assertFalse(engine.step(.05, states)['dispatched'])
        states[0] = replace(states[0], x_m=1.35, status='executing')
        result = engine.step(.1, states)
        self.assertEqual(result['dispatched'][0]['robots'], ['robot_4', 'robot_3'])
        self.assertEqual(len(result['active']), 2)

    def test_edge_stage2_cooperative_overlap_reset_and_export(self):
        from edgeai_autonomy.edge_service import EdgeStage2Engine
        bundle = self._make_arena_bundle()
        engine = EdgeStage2Engine(bundle, planner_radius=0.30, headway_s=5.0)
        states = [
            RobotState('robot_1', 'sim', 'idle', 0.0, True, 1.0, 2.5, 0.0, 0.0, 0.0),
            RobotState('robot_2', 'sim', 'idle', 0.0, True, 2.2, 1.2, 0.0, 0.0, 0.0),
            RobotState('robot_3', 'sim', 'idle', 0.0, True, 2.8, 1.2, 0.0, 0.0, 0.0),
            RobotState('robot_4', 'sim', 'idle', 0.0, True, 3.5, 3.5, 0.0, 0.0, 0.0),
        ]
        step0 = engine.step(0.0, states)
        self.assertEqual(len(step0['dispatched']), 2)  # 1 normal (1 robot) + 1 cooperative (2 robots) in parallel!
        coop_job = next(j for j in step0['active'] if j['target']['kind'] == 'cooperative')
        norm_job = next(j for j in step0['active'] if j['target']['kind'] == 'normal')

        # Park assigned robots at their exact planned slots and verify cooperative timer resets if 1 robot moves
        slot_by_robot = {}
        for job in (coop_job, norm_job):
            for rid, sl in zip(job['robots'], job['slots']):
                slot_by_robot[rid] = (job['assignment_id'], sl['pose'])

        # Run 6.0 s, then move one cooperative robot briefly at t=6.0 s -> cooperative must NOT finish at 10.5 s!
        completed_at_11 = None
        for step_idx in range(1, 230):
            t = round(step_idx * 0.1, 3)
            cur = []
            for i in range(1, 5):
                rid = f'robot_{i}'
                if rid in slot_by_robot:
                    aid, pose = slot_by_robot[rid]
                    moving = (rid == coop_job['robots'][0] and abs(t - 6.0) < 0.05)
                    v_lin = 0.08 if moving else 0.0
                    st = 'executing' if moving else 'holding'
                    cur.append(RobotState(rid, 'sim', st, t, True, pose[0], pose[1], pose[2], v_lin, 0.0, aid))
                else:
                    cur.append(RobotState(rid, 'sim', 'idle', t, True, 3.5, 3.5, 0.0, 0.0, 0.0))
            res = engine.step(t, cur)
            if abs(t - 11.0) < 1e-6:
                completed_at_11 = {c['marker_id'] for c in res['completed']}
            if res['all_completed']:
                # Cooperative hold restarted after t=6.0 s, so total completion must be >= 16.35 s!
                self.assertGreaterEqual(t, 16.3)
                break
        else:
            self.fail('Stage 2 did not complete after cooperative hold restart')
        # At t=11.0 s, normal target (1) finished, while cooperative target (2) had reset at t=6.0 s!
        self.assertEqual(completed_at_11, {1})

        with tempfile.TemporaryDirectory() as out_tmp:
            fin = engine.finish(Path(out_tmp), states, t)
            self.assertEqual(fin['summary']['status'], 'completed')
            for fname in ('task_allocation.csv', 'rescue_results.csv', 'robots.csv'):
                self.assertTrue((Path(out_tmp) / fname).is_file())

    def test_stage3_composite_waypoints_availability_and_after_sequencing(self):
        bundle = self._make_arena_bundle()
        planner = ParkingPlanner(bundle, 0.30)
        aliases, summaries = build_target_aliases(planner.targets)
        self.assertEqual(aliases['S1'], 'marker_1')
        self.assertEqual(aliases['C1'], 'marker_2')

        retained = dict(rescues=[dict(target_id='marker_1', marker_id=1)], assignments=[], robots=[])
        engine = DynamicStage3Engine(planner, retained, normals={1: (1., 0., 0.), 2: (0., 1., 0.)})

        states = [
            RobotState('robot_1', 'sim', 'idle', 0.0, True, 1.2, 2.5, 0.0, 0.0, 0.0),
            RobotState('robot_2', 'sim', 'idle', 0.0, True, 2.0, 1.5, 0.0, 0.0, 0.0),
            RobotState('robot_3', 'sim', 'idle', 0.0, True, 2.8, 1.5, 0.0, 0.0, 0.0),
            RobotState('robot_4', 'sim', 'idle', 0.0, True, 3.5, 2.5, 0.0, 0.0, 0.0),
        ]

        p1 = 'Complete a normal rescue at target S1 with robot_1 after passing through waypoint (1.5, 2.0), and after that perform a cooperative rescue at target C1.'
        p2 = 'robot_1 is out of service! Disable robot_1 and reassign its ongoing rescue to another available robot without waypoints.'
        fake_llm = FakeLiveLLM({
            p1: {
                'ops': [
                    dict(op='create', task='s3-1', target='S1', count=1,
                         robots=['robot_1'], waypoints=[[1.5, 2.0]]),
                    dict(op='create', task='s3-2', target='C1', count=2, after='s3-1'),
                ]
            },
            p2: {
                'ops': [
                    dict(op='set_availability', unavailable_robots=['robot_1']),
                    dict(op='update', task='s3-1', robots=[], waypoints=[]),
                ]
            },
        })

        r1 = engine.submit_instruction(p1, fake_llm, states, 0.0, event_id='e1')
        self.assertEqual(r1['status'], 'accepted')
        s0 = engine.step(0.0, states)
        # Only s3-1 dispatches first because s3-2 has `after: "s3-1"`!
        self.assertEqual([j['assignment_id'] for j in s0['active']], ['s3-1-v1'])
        self.assertEqual(s0['active'][0]['robots'], ['robot_1'])

        # Even if robot_1 sits at S1's slot before hitting the mandatory waypoint, hold must NOT start!
        slot1 = s0['active'][0]['slots'][0]['pose']
        for k in range(1, 15):
            t = round(k * 0.1, 3)
            st = list(states)
            st[0] = RobotState('robot_1', 'sim', 'holding', t, True, slot1[0], slot1[1], slot1[2], 0.0, 0.0, 's3-1-v1')
            for j in range(1, 4):
                st[j] = RobotState(f'robot_{j+1}', 'sim', 'idle', t, True, states[j].x_m, states[j].y_m, 0.0, 0.0, 0.0)
            engine.step(t, st)
        self.assertIsNone(engine.active_runs['s3-1']['hold'].since)

        # At t=2.0 s, submit mid-run unavailability + reallocation instruction p2!
        st_at_2 = [RobotState(f'robot_{i+1}', 'sim', 'executing' if i == 0 else 'idle',
                              2.0, True, states[i].x_m, states[i].y_m, 0.0,
                              0.10 if i == 0 else 0.0, 0.0) for i in range(4)]
        r2 = engine.submit_instruction(p2, fake_llm, st_at_2, 2.0, event_id='e2')
        self.assertEqual(r2['status'], 'accepted')
        s_cancel = engine.step(2.05, st_at_2)
        self.assertIn('s3-1-v1', s_cancel['cancel_assignments'])

        # Bring robot_1 to a confirmed physical stop for >= 0.45 s -> s3-1-v2 dispatches on a non-robot_1 robot!
        dispatched_v2 = None
        for k in range(1, 10):
            t = round(2.1 + k * 0.1, 3)
            st_idle = [RobotState(f'robot_{i+1}', 'sim', 'idle', t, True, states[i].x_m, states[i].y_m, 0.0, 0.0, 0.0)
                       for i in range(4)]
            res = engine.step(t, st_idle)
            if res['dispatched']:
                dispatched_v2 = res['dispatched'][0]
                break
        self.assertIsNotNone(dispatched_v2)
        self.assertEqual(dispatched_v2['assignment_id'], 's3-1-v2')
        self.assertNotIn('robot_1', dispatched_v2['robots'])

        # Complete s3-1-v2 (10.35 s hold), which automatically unlocks and dispatches `after: "s3-1"` task s3-2-v1!
        v2_robot = dispatched_v2['robots'][0]
        v2_slot = dispatched_v2['slots'][0]['pose']
        t_cur = t
        s3_2_job = None
        for k in range(1, 120):
            t_cur = round(t_cur + 0.1, 3)
            st_step = []
            for i in range(4):
                rid = f'robot_{i+1}'
                if rid == v2_robot:
                    st_step.append(RobotState(rid, 'sim', 'holding', t_cur, True, v2_slot[0], v2_slot[1], v2_slot[2], 0.0, 0.0, 's3-1-v2'))
                else:
                    st_step.append(RobotState(rid, 'sim', 'idle', t_cur, True, states[i].x_m, states[i].y_m, 0.0, 0.0, 0.0))
            res = engine.step(t_cur, st_step)
            if any(d['task'] == 's3-2' for d in res['dispatched']):
                s3_2_job = next(d for d in res['dispatched'] if d['task'] == 's3-2')
                break
        self.assertIsNotNone(s3_2_job)
        self.assertEqual(len(s3_2_job['robots']), 2)
        self.assertNotIn('robot_1', s3_2_job['robots'])

        # Complete cooperative s3-2-v1 (both robots holding simultaneously for >= 10.35 s)
        coop_slots = dict(zip(s3_2_job['robots'], [sl['pose'] for sl in s3_2_job['slots']]))
        for k in range(1, 120):
            t_cur = round(t_cur + 0.1, 3)
            st_step = []
            for i in range(4):
                rid = f'robot_{i+1}'
                if rid in coop_slots:
                    p = coop_slots[rid]
                    st_step.append(RobotState(rid, 'sim', 'holding', t_cur, True, p[0], p[1], p[2], 0.0, 0.0, 's3-2-v1'))
                else:
                    st_step.append(RobotState(rid, 'sim', 'idle', t_cur, True, states[i].x_m, states[i].y_m, 0.0, 0.0, 0.0))
            res = engine.step(t_cur, st_step)
            if res['all_tasks_terminal']:
                break
        self.assertTrue(res['all_tasks_terminal'])
        self.assertEqual(len(res['completed']), 2)

        with tempfile.TemporaryDirectory() as out_dir:
            exp = engine.export(Path(out_dir), st_step)
            self.assertTrue(exp['llm_inference'])
            self.assertFalse(exp['test_only'])
            for fname in exp['files']:
                self.assertTrue((Path(out_dir) / fname).is_file())
            llm_doc = json.loads((Path(out_dir) / 'llm_outputs.json').read_text())
            self.assertTrue(llm_doc['llm_inference'])
            self.assertFalse(llm_doc['test_only'])

    def test_llm_helper_forbids_cloud_and_strips_think_tags(self):
        with self.assertRaises(ValueError):
            EdgeLLMInterpreter(url='https://api.openai.com/v1/chat/completions')
        parsed = extract_json_object('<think>reasoning here</think>\n```json\n{"op":"cancel","task":"s3-1"}\n```')
        self.assertEqual(parsed, {'op': 'cancel', 'task': 's3-1'})


if __name__ == '__main__':
    unittest.main()
