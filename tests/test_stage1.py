import csv
import hashlib
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from edgeai_autonomy.guard import Guard
from edgeai_autonomy.mission import Mission
from edgeai_autonomy.stage1 import StageOne, StageEnded
from edgeai_autonomy.stage_contract import Action, Fleet, LocalExecutor, RobotState, StageClock, Target
from edgeai_autonomy.task1_artifacts import publish_snapshot
from edgeai_autonomy.task1_evaluation import evaluate_stop
from edgeai_autonomy.task2a_contract import load_handover


class Interfaces(unittest.TestCase):
    def setUp(self):
        self.fleet = Fleet(['a', 'b', 'c', 'd'])
        self.robot = RobotState('a', 'test', 'idle', 1., True, 0., 0., 0., 0., 0.)
        self.fleet.update(self.robot, 1.)
        self.action = Action('task', 2, 'marker_7', 1, 'assignment', 'a', 'navigate', 1., goal_map=(2., 1., 0.))

    def test_new_clock_per_stage_and_idempotent_start(self):
        clock = StageClock(10., lambda: 15.)
        with self.assertRaises(RuntimeError):
            clock.elapsed()
        clock.begin(5.)
        clock.begin(5.)
        self.assertEqual(clock.elapsed(), 10.)
        with self.assertRaises(ValueError):
            clock.begin(8.)
        other = StageClock(10., lambda: 15.)
        other.begin()
        self.assertEqual(other.elapsed(), 0.)

    def test_freshness_and_frames(self):
        self.fleet.update(replace(self.robot, sample_s=.5), 1.)
        self.assertEqual(self.fleet.snapshot(1.)[0], self.robot)
        self.assertFalse(self.robot.usable(2.1, 1.))
        self.assertEqual(self.fleet.snapshot(2.1)[0].status, 'offline')
        with self.assertRaises(ValueError):
            Fleet(['a', 'a', 'b', 'c'])
        for fields in [dict(frame_id='odom'), dict(yaw_rad=float('nan')), dict(localized=False)]:
            with self.assertRaises(ValueError):
                replace(self.robot, **fields)
        target = Target('virtual_1', None, 'virtual', 0., 1., 2)
        with self.assertRaises(ValueError):
            replace(target, marker_id=7)

    def test_late_reply_cannot_clear_new_owner(self):
        executor = LocalExecutor(self.fleet)
        a = Action(**json.loads(json.dumps(asdict(self.action))))
        ack = executor.send(a)
        self.assertEqual(ack, executor.send(a))
        b = replace(a, assignment_id='next', version=2)
        with self.assertRaises(ValueError):
            executor.send(b)
        executor.send(replace(a, command='cancel', goal_map=None))
        executor.send(b)
        self.assertFalse(executor.receive(replace(ack, status='succeeded')))
        self.assertEqual(executor.active['a'], b)
        self.assertTrue(executor.receive(replace(b, status='succeeded')))
        with self.assertRaises(ValueError):
            executor.send(replace(b, version=3, time_s=3.))


class StageTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)
        self.grid = grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp.sec = 9
        grid.info.origin.orientation.w = 1.
        grid.info.resolution = .05
        grid.info.width = grid.info.height = 2
        grid.data = [0, -1, 100, 0]
        self.target = dict(id=7, type='normal', frame_id='map', position=[1., 2., .3],
                           normal=[1., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.], last_seen_sim_time=9.)
        self.node = n = NS(config={'mission_timeout_sim_seconds': 10.}, create_subscription=Mock(),
                           create_publisher=Mock(), now=lambda: 10.01, stop=Mock(), transition=Mock(),
                           grid=grid, targets=[], output=self.path)
        n.stage = self.stage = StageOne(n)
        self.stage.clock.now = lambda: n.now()
        self.stage.clock.begin(0.)
        self.stage.ready = True
        self.stage.stop_and_confirm = Mock(return_value={'confirmed': True})

    def test_zero_targets_timeout_during_navigation_freezes_at_cutoff(self):
        n = self.node
        with self.assertRaises(StageEnded):
            self.stage.check()
        def while_stopping():
            Mission.on_grid(n, OccupancyGrid())
            Mission.on_targets(n, String(data=json.dumps([self.target])))
            return {'confirmed': True}
        self.stage.stop_and_confirm.side_effect = while_stopping
        report = {}
        self.stage.finish(report, 'time_limit')
        self.assertEqual(report['cutoff_sim_s'], 10.)
        self.assertEqual(report['status'], 'partial')
        self.assertEqual(n.targets, [])
        self.assertIs(n.grid, self.grid)
        with self.assertRaises(ValueError):
            load_handover(self.path)
        package = load_handover(self.path, allow_partial=True)
        self.assertEqual(package['targets'], [])
        self.assertEqual(len(package['robots']), 4)
        np.testing.assert_array_equal(package['map_data'], [[0, -1], [100, 0]])
        with (self.path/'robots.csv').open() as f:
            self.assertEqual(len(list(csv.DictReader(f))), 4)
        for file in self.path.iterdir():
            self.assertEqual(file.stat().st_mode & 0o222, 0)
        with self.assertRaises(FileExistsError):
            publish_snapshot(self.path, n.grid, [self.target], self.stage.fleet.snapshot(10.),
                             start=0., elapsed=10., reason='time_limit', stopped=True, axle_x=.0875)
        self.assertEqual(load_handover(self.path, allow_partial=True)['targets'], [])

    def test_progress_snapshot_excludes_late_map_and_targets(self):
        self.stage.clock.budget = 360.
        self.stage.pending = [180, 300]
        self.node.now = lambda: 180.1
        self.stage.record_progress()
        self.node.targets = [self.target]
        self.node.grid = OccupancyGrid()
        self.stage.save_progress()
        with np.load(self.path/'progress_180.npz') as row:
            self.assertEqual(row['target_count'], 0)
            self.assertEqual(row['map_sample_s'], 9.)

    def test_referee_stop_and_one_target(self):
        self.node.now = lambda: 9.5
        self.node.targets = [self.target]
        self.stage.on_peer(String(data=json.dumps(asdict(RobotState('robot_2','fixture','unlocalized',9.)))))
        report = {}
        self.stage.finish(report, 'referee_stop')
        self.assertEqual(report['status'], 'partial')
        self.assertEqual(load_handover(self.path, allow_partial=True)['targets'], [self.target])
        self.assertIn('unlocalized', (self.path/'robots.csv').read_text())
        self.assertIn('marker_7', (self.path/'targets.csv').read_text())
        csv_path = self.path/'robots.csv'
        csv_path.chmod(0o644)
        csv_path.write_text('mutated')
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            load_handover(self.path, allow_partial=True)

    def test_rehashed_csv_cannot_silently_disagree_with_marker(self):
        self.node.targets = [self.target]
        self.stage.finish({}, 'time_limit')
        path = self.path/'targets.csv'
        path.chmod(0o644)
        path.write_text(path.read_text().replace('marker_7', 'marker_42'))
        manifest = self.path/'handover.json'
        data = json.loads(manifest.read_text())
        data['sha256']['targets.csv'] = hashlib.sha256(path.read_bytes()).hexdigest()
        manifest.chmod(0o644)
        manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, 'CSV does not match'):
            load_handover(self.path, allow_partial=True)

    def test_cancel_timeout_remains_bounded_with_frozen_ros_time(self):
        n = self.node
        n.odom = n.goal_handle = n.action_result = n.cancel_request = None
        n.pending_goal = Mock()
        n.pending_goal.done.return_value = False
        n.action_name = 'navigate_to_pose'
        self.stage.end('time_limit')
        with patch('edgeai_autonomy.stage1.rclpy.spin_once'), patch(
                'edgeai_autonomy.stage1.time.monotonic', side_effect=range(16)):
            result = StageOne.stop_and_confirm(self.stage)
        self.assertFalse(result['confirmed'])
        self.assertFalse(n.pending_goal.result.called)

    def test_completed_still_loads_without_flag(self):
        self.node.now = lambda: 9.7
        self.stage.finish({}, 'reachable_viewpoints_exhausted')
        self.assertEqual(load_handover(self.path)['manifest']['status'], 'completed')

    def test_missing_map_and_failed_stop(self):
        self.node.grid = None
        self.stage.ready = False
        self.stage.stop_and_confirm.return_value = {'confirmed': False}
        report = {}
        self.stage.finish(report, 'exception')
        self.assertEqual(report['status'], 'failed')
        self.assertEqual(set(report['failures']), {'map_missing','startup_failed','stop_failed','mission_exception'})
        self.assertFalse((self.path/'handover.json').exists())

    def test_unconfirmed_stop_is_never_consumable(self):
        self.stage.stop_and_confirm.return_value = {'confirmed': False}
        report = {}
        self.stage.finish(report, 'time_limit')
        self.assertEqual(report['status'], 'failed')
        with self.assertRaises(ValueError):
            load_handover(self.path, allow_partial=True)

    def test_future_map_or_target_rejected(self):
        self.node.targets = [dict(self.target, last_seen_sim_time=10.1)]
        report = {}
        self.stage.finish(report, 'time_limit')
        self.assertIn('export_failed', report['failures'])
        self.assertFalse((self.path/'handover.json').exists())

    def test_pending_acceptance_cancelled_and_odometry_confirmed(self):
        n = self.node
        n.odom = Odometry()
        n.guard_detail = dict(reason='stage_stopped', applied_v_w=[0., 0.])
        n.action_name = 'navigate_to_pose'
        n.goal_handle = n.action_result = n.cancel_request = None
        n.pending_goal = Mock()
        handle = n.pending_goal.result.return_value
        handle.get_result_async.return_value.done.side_effect = [False, True]
        handle.get_result_async.return_value.result.return_value.status = 5
        self.stage.end('time_limit')
        def spin(*args, **kwargs):
            n.odom.header.stamp.sec = 10
            n.odom.header.stamp.nanosec += 90000000
            n.now = lambda: 10 + n.odom.header.stamp.nanosec * 1e-9
        with patch('edgeai_autonomy.stage1.rclpy.spin_once', side_effect=spin):
            result = StageOne.stop_and_confirm(self.stage)
        self.assertTrue(result['confirmed'])
        self.assertEqual(result['action_terminal'], 5)
        handle.cancel_goal_async.assert_called_once()

    @patch('edgeai_autonomy.mission.camera_observation_goals')
    def test_only_defer_transit_spin_for_reachable_fresh_marker_view(self, goals):
        n = self.node
        n.camera_model = lambda: {}
        n.config.update(camera_aware_observation=True, marker_size_m=.16)
        n.observation_visited = []
        n.position = lambda: (0., 0., 0.)
        n.hints = [{'id': 7, 'last_seen_sim_time': 9.}]
        transit = {'final_viewpoint': False}
        goals.return_value = []
        self.assertFalse(Mission.prioritize_marker(n, transit, {}))
        goals.return_value = [dict(hint_id=7, final_viewpoint=True)]
        self.assertTrue(Mission.prioritize_marker(n, transit, {}))
        self.assertFalse(Mission.prioritize_marker(n, {'final_viewpoint': True}, {}))
        n.targets = [self.target]
        self.assertFalse(Mission.prioritize_marker(n, transit, {}))
        n.targets = []
        n.now = lambda: 130.
        self.assertFalse(Mission.prioritize_marker(n, transit, {}))

    def test_guard_latch_survives_late_command(self):
        raw = Twist()
        raw.linear.x = .1
        g = NS(stage_budget=10., deadline=10., stage_stopped=False, command_at=1., scan_at=1.,
               heartbeat_at=1., raw=raw, blocked=False, publisher=Mock(), status=Mock(),
               get_clock=lambda: NS(now=lambda: NS(nanoseconds=10000000000)))
        with patch('edgeai_autonomy.guard.time.monotonic', return_value=1.):
            Guard.tick(g)
            self.assertTrue(g.stage_stopped)
            Guard.command(g, raw)
            Guard.tick(g)
            self.assertEqual(g.publisher.publish.call_args.args[0].linear.x, 0.)

    def test_truth_check_fails_on_motion_and_trace_gap(self):
        trace = [dict(time=i*.1, robots={'robot1':[0.,0.,0.]}) for i in range(10)]
        self.assertTrue(evaluate_stop(trace, 0.)['passed'])
        self.assertFalse(evaluate_stop(trace[3:], 0.)['passed'])
        trace[-1]['robots']['robot1'][0] = .05
        self.assertFalse(evaluate_stop(trace, 0.)['passed'])
