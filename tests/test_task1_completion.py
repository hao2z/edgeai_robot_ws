"""Task 1 must not stop at the first marker or claim success at a goal limit."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np
from edgeai_autonomy.mission import Mission, catalogue_complete


class Task1CompletionTests(unittest.TestCase):
    def test_practice_needs_every_id_and_no_unconfirmed_hint(self):
        node = SimpleNamespace(config={}, targets=[{'id': 7}], hints=[], now=lambda: 15.)
        self.assertFalse(catalogue_complete(node))
        node.config['practice_catalogue'] = [7, 9]
        self.assertFalse(catalogue_complete(node))
        node.targets.append({'id': 9})
        self.assertTrue(catalogue_complete(node))
        node.hints.append({'id': 10, 'last_seen_sim_time': 14.})
        self.assertFalse(catalogue_complete(node))

    def test_practice_rechecks_frontiers_without_repeating_camera_sweep(self):
        node = SimpleNamespace(config={'practice_catalogue': [7]}, targets=[{'id': 7}], hints=[])
        grid = np.zeros((60,60), dtype=int)
        grid[:,45:] = 100
        grid[20:27,45:] = -1
        inputs = (grid,.05,(0.,0.),(.5,1.2,0.),[])
        with patch('edgeai_autonomy.mission.coverage_goals') as survey:
            goals, _, pending = Mission.select_exploration_goal(node, inputs, [], {}, True, {'x':1.})
            self.assertFalse(goals)
            self.assertIsNone(pending)
            grid[20:36,45:] = -1
            goals, purpose, _ = Mission.select_exploration_goal(node, inputs, [], {}, True, None)
            self.assertTrue(goals)
            self.assertEqual(purpose, 'exploration_frontier')
            survey.assert_not_called()
        node.targets = []
        grid[27:36,45:] = 100
        goals, _, _ = Mission.select_exploration_goal(node, inputs, [], {}, True, None)
        self.assertTrue(goals)

    def run_mission(self, candidates, budget=3, targets=None, coverage=None, committed=None, failed_goals=None, initial_frontiers=1,
                    recheck_seconds=0., fresh_map=True):
        with TemporaryDirectory() as directory:
            output=Path(directory)
            (output/'map.yaml').write_text('image: map.pgm\n')
            grid=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=0)),
                data=np.zeros(100).tolist(), info=SimpleNamespace(height=10,width=10,
                resolution=.1, origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.))))
            node=SimpleNamespace(output=output,config={'exploration_completion':'reachable_viewpoints_exhausted',
                'exploration_max_goals':budget,'exploration_clearance_m':.1,'observation_clearance_m':.45,'exploration_min_goals':1,
                'task_mode':'mapping_only','required_marker_ids':[], 'failed_goal_cooldown_sim_seconds':120.,
                'completion_recheck_seconds':recheck_seconds}, grid=grid, odom=object(),
                position=lambda:(.5,.5,0.),wait=Mock(),wait_for_navigation=Mock(),now=lambda:10.,
                transition=Mock(),scan=Mock(),targets=targets or [], hints=[],visited=[],observation_visited=[],surveyed=[],
                failed_goals=failed_goals or [],nav_successes=initial_frontiers,observation_successes=0,consecutive_failures=0,
                goal_handle=None,stop=Mock(),history=[],trajectory=[],navigate=Mock(return_value=True))
            node.targets_ready=lambda:bool(node.targets)
            node.wait_for_blocked_retry=lambda:Mission.wait_for_blocked_retry(node)
            node.select_exploration_goal=lambda *args:Mission.select_exploration_goal(node,*args)
            def wait(predicate, wall_timeout, description):
                if description.startswith('completion recheck'):
                    self.assertFalse(predicate())
                    now=node.now()+recheck_seconds
                    node.now=lambda:now
                    if fresh_map:
                        from copy import deepcopy
                        node.grid=deepcopy(node.grid)
                        if fresh_map != 'same_stamp':
                            node.grid.header.stamp.sec=int(now)
                        node.grid.data[0]=42
                    if not predicate():
                        raise RuntimeError('Timed out: '+description)
            node.wait.side_effect=wait
            with patch('edgeai_autonomy.mission.frontier_goals',side_effect=candidates) as frontiers, \
                 patch('edgeai_autonomy.mission.coverage_goals',side_effect=coverage or [[]]) as sweep, \
                 patch('edgeai_autonomy.mission.committed_goal',side_effect=committed or [[]]) as route, \
                 patch('edgeai_autonomy.mission.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout='',stderr='')), \
                 patch('edgeai_autonomy.mission.export_handover') as export, \
                 patch('edgeai_autonomy.mission.rclpy.spin_once'):
                success=Mission.run(node)
                self.scan_count = node.scan.call_count
                self.route_calls = route.call_args_list
                self.coverage_calls = sweep.call_count
                self.frontier_inputs = frontiers.call_args_list
                self.navigation_count = node.navigate.call_count
                report=json.loads((output/'mission.json').read_text())
                return success,report,frontiers.call_count,export.call_count

    def test_completion_rechecks_fresh_map_before_export(self):
        success,_,calls,exports=self.run_mission([[],[]],coverage=[[],[]],recheck_seconds=3.)
        self.assertTrue(success)
        self.assertEqual((calls,exports),(2,1))
        self.assertEqual(self.frontier_inputs[0].args[0][0,0],0)
        self.assertEqual(self.frontier_inputs[1].args[0][0,0],42)

    def test_new_work_during_completion_settle_resumes_navigation(self):
        candidate={'x':1.,'y':1.,'yaw':0.,'score':1.}
        success,_,calls,exports=self.run_mission([[],[candidate],[],[]],budget=4,
            coverage=[[],[],[]],recheck_seconds=3.)
        self.assertTrue(success)
        self.assertEqual(self.navigation_count,1)
        self.assertEqual((calls,exports),(4,1))

    def test_stale_map_during_completion_is_failure(self):
        success,report,calls,exports=self.run_mission([[]],recheck_seconds=3.,fresh_map=False)
        self.assertFalse(success)
        self.assertIn('completion recheck',report['error'])
        self.assertEqual((calls,exports),(1,0))

    def test_republished_map_with_same_stamp_cannot_confirm_completion(self):
        success,report,_,exports=self.run_mission([[]],recheck_seconds=3.,fresh_map='same_stamp')
        self.assertFalse(success)
        self.assertIn('completion recheck',report['error'])
        self.assertEqual(exports,0)

    def test_confirmed_target_does_not_end_exploration(self):
        candidate={'x':1.,'y':1.,'yaw':0.,'score':1.}
        success,report,calls,exports=self.run_mission([[candidate],[]],targets=[{'id':1}])
        self.assertTrue(success)
        self.assertEqual(calls,2)
        self.assertEqual(exports,1)

    def test_goal_budget_is_failure_not_coverage(self):
        candidate={'x':1.,'y':1.,'yaw':0.,'score':1.}
        success,report,_,exports=self.run_mission([[candidate]],budget=1,targets=[{'id':1}])
        self.assertFalse(success)
        self.assertIn('budget',report['error'])
        self.assertEqual(exports,0)

    def test_no_targets_can_finish_without_waiting_for_invented_count(self):
        success,_,_,exports=self.run_mission([[]])
        self.assertTrue(success)
        self.assertEqual(exports,1)

    def test_surface_destination_stays_committed_between_transit_segments(self):
        transit={'x':1.,'y':0.,'yaw':0.,'score':1.,'frontier_x':3.,'frontier_y':0.,
                 'final_yaw':1.57,'final_viewpoint':False}
        final={'x':3.,'y':0.,'yaw':1.57,'score':1.,'final_viewpoint':True}
        success,_,_,_=self.run_mission([[],[]],budget=4,coverage=[[transit],[]],committed=[[final]])
        self.assertTrue(success)
        self.assertEqual(self.route_calls[0].args[4],{'x':3.,'y':0.,'yaw':1.57,'score':1.})
        self.assertEqual(self.scan_count,2)  # initial scan and final observation, no transit spin
        self.assertEqual(self.coverage_calls,2)

    def test_historical_block_does_not_prevent_verified_exhaustion(self):
        success,_,_,exports=self.run_mission([[],[]],coverage=[[],[]],failed_goals=[(1.,1.,0.)])
        self.assertTrue(success)
        self.assertEqual(exports,1)

    def test_temporarily_hidden_remaining_work_is_not_reported_complete(self):
        remaining={'x':1.,'y':1.,'yaw':0.,'score':1.}
        success,report,_,exports=self.run_mission([[],[remaining]],budget=1,coverage=[[]],failed_goals=[(1.,1.,0.)])
        self.assertFalse(success)
        self.assertIn('budget',report['error'])
        self.assertEqual(exports,0)

    def test_surface_navigation_counts_as_exploration_when_no_frontier_action_succeeds(self):
        final={'x':1.,'y':1.,'yaw':0.,'score':1.,'final_viewpoint':True}
        success,report,_,exports=self.run_mission([[],[]],coverage=[[final],[]],initial_frontiers=0)
        self.assertTrue(success)
        self.assertEqual(report['completed_frontier_goals'],0)
        self.assertEqual(report['completed_observation_goals'],1)
        self.assertEqual(exports,1)

    def test_exhaustion_without_any_successful_navigation_is_not_success(self):
        success,report,_,exports=self.run_mission([[]],initial_frontiers=0)
        self.assertFalse(success)
        self.assertIn('Insufficient',report['error'])
        self.assertEqual(exports,0)

    def test_navigation_history_does_not_count_as_completed_camera_survey(self):
        node=SimpleNamespace(config={'observation_clearance_m':.45},surveyed=[],
            targets_ready=lambda:True,transition=Mock())
        inputs=(np.zeros((20,20)),.05,(0.,0.),(.5,.5,0.),[(.7,.7)])
        with patch('edgeai_autonomy.mission.frontier_goals',return_value=[]), \
             patch('edgeai_autonomy.mission.coverage_goals',return_value=[]) as survey:
            Mission.select_exploration_goal(node,inputs,[],{'clearance':.4},True,None)
            self.assertEqual(survey.call_args.args[4],[])
            self.assertTrue(survey.call_args.kwargs['allow_stationary'])
