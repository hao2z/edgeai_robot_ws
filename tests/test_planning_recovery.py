import math
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock,patch
import numpy as np
from edgeai_autonomy.geometry import planning_escape
from edgeai_autonomy.mission import Mission


class PlanningRecoveryTests(unittest.TestCase):
    def test_escape_moves_away_from_inflation_without_rotating(self):
        grid=np.zeros((20,20),dtype=int);grid[:,:3]=100
        for heading,direction in ((0.,1.),(math.pi,-1.)):
            plan=planning_escape(grid,.1,(0.,0.),(.55,.55,heading),.45,0.)
            self.assertIsNotNone(plan)
            self.assertEqual(plan['v'],direction*.05)
            self.assertLessEqual(plan['distance_m'],.35)
            self.assertLess(plan['initial_clearance_m'],plan['target_clearance_m'])

    def test_unknown_space_or_already_free_start_never_requests_escape(self):
        grid=np.zeros((20,20),dtype=int);grid[:,:3]=100;grid[:,7:]=-1
        self.assertIsNone(planning_escape(grid,.1,(0.,0.),(.55,.55,0.),.45,0.))
        grid[:,7:]=0
        self.assertIsNone(planning_escape(grid,.1,(0.,0.),(1.,1.,0.),.45,0.))

    def state(self):
        grid=SimpleNamespace(data=[0],info=SimpleNamespace(height=1,width=1,resolution=.05,
            origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.))),
            header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=0)))
        node=SimpleNamespace(config={'global_planner_radius_m':.39},grid=grid,
            guard_received=time.monotonic(),guard_detail={'reason':'ready'},
            position=lambda:(1.,1.,0.),transition=Mock(),stop=Mock(),clock=0.)
        node.now=lambda:node.clock
        node.tick=lambda:setattr(node,'clock',node.clock+.25)
        return node

    @patch('edgeai_autonomy.mission.planning_escape',return_value={'v':.05,'distance_m':.2})
    @patch('edgeai_autonomy.mission.clearance_at',side_effect=[.3,.45])
    def test_recovery_stops_when_planning_clearance_is_restored(self,clearance,plan):
        node=self.state()
        self.assertTrue(Mission.recover_planning_clearance(node))
        self.assertEqual(node.stop.publish.call_args.args[0].linear.x,0.)
        self.assertEqual(node.stop.publish.call_args_list[0].args[0].linear.x,.05)
        self.assertEqual(node.clock,.5)

    @patch('edgeai_autonomy.mission.planning_escape',return_value={'v':.05,'distance_m':.2})
    def test_recovery_refuses_stale_guard_and_stops(self,plan):
        node=self.state();node.guard_detail={'reason':'stale_input'}
        self.assertFalse(Mission.recover_planning_clearance(node))
        self.assertTrue(all(call.args[0].linear.x==0. for call in node.stop.publish.call_args_list))

    def test_blocked_retry_is_bounded_and_only_releases_oldest_goal(self):
        node=SimpleNamespace(config={'failed_goal_cooldown_sim_seconds':120.},clock=10.,
            failed_goals=[(1.,1.,0.),(2.,2.,9.)],consecutive_failures=2,transition=Mock(),stop=Mock())
        node.now=lambda:node.clock
        def wait(predicate,wall_timeout,description):
            self.assertFalse(predicate());node.clock+=5.;self.assertTrue(predicate())
        node.wait=wait
        Mission.wait_for_blocked_retry(node)
        self.assertEqual(node.failed_goals,[(2.,2.,9.)])
        self.assertEqual(node.clock,15.)

    def test_navigation_retries_once_after_planning_escape(self):
        from builtin_interfaces.msg import Time
        for retry_success in (True,False):
            node=SimpleNamespace(config={'global_planner_radius_m':.39},
                get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
                transition=Mock(),nav=object(),recover_planning_clearance=Mock(return_value=True),
                last_action_result={})
            outcomes=iter((False,retry_success))
            def action(*args,**kwargs):
                succeeded=next(outcomes)
                node.last_action_result={'error_code':0 if succeeded else 208,'reason':'action_result'}
                return succeeded
            node.action=Mock(side_effect=action)
            self.assertEqual(Mission.navigate(node,1.,2.,0.,'surface_observation'),retry_success)
            self.assertEqual(node.action.call_count,2)
            node.recover_planning_clearance.assert_called_once()
