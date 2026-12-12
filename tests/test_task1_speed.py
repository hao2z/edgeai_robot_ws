"""Longer segments still follow known-free paths and honor Task 1 config."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import numpy as np
import yaml
from launch import LaunchContext
from ament_index_python.packages import get_package_share_directory
from edgeai_autonomy.geometry import coverage_goals, committed_goal, prefer_turn_space, clearance_at


class Task1SpeedTests(unittest.TestCase):
    def test_longer_segment_does_not_cut_wall(self):
        grid=np.zeros((70,70),dtype=int)
        grid[:,30:33]=100
        grid[50:60,30:33]=0
        target={'x':5.,'y':2.,'yaw':1.2,'score':1.}
        robot=(2.,2.,0.)
        goal=committed_goal(grid,.1,(0.,0.),robot,target,clearance=.2,segment_length=1.4)[0]
        # The route must initially move along the wall toward the distant opening.
        self.assertLess(goal['x'],3.)
        self.assertGreater(goal['y'],2.)
        self.assertLessEqual(np.linalg.norm(np.array([goal['x'],goal['y']])-robot[:2]),1.5)
        self.assertEqual((goal['frontier_x'],goal['frontier_y'],goal['final_yaw']),(5.,2.,1.2))
        self.assertFalse(goal['final_viewpoint'])
        self.assertGreaterEqual(clearance_at(grid,.1,(0.,0.),(goal['x'],goal['y'])),.2)

    def test_cached_turn_clearance_matches_original_distance_field(self):
        grid=np.zeros((30,30),dtype=int);grid[12:16,12:16]=100
        candidates=[{'x':.5,'y':.5,'yaw':2.,'score':1.}, {'x':1.1,'y':1.1,'yaw':2.,'score':2.}]
        prefer_turn_space(candidates,grid,.1,(0.,0.),(.2,.2,0.),.44)
        for candidate in candidates:
            self.assertAlmostEqual(candidate['turn_clearance_m'],clearance_at(grid,.1,(0.,0.),(candidate['x'],candidate['y'])))

    def test_launch_uses_task1_navigation_configuration(self):
        package=Path(get_package_share_directory('edgeai_autonomy'))
        spec=importlib.util.spec_from_file_location('task1_nav_test',package/'launch/midterm_navigation.launch.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as temp:
            context=LaunchContext()
            context.launch_configurations.update(robot_namespace='',output=temp,map='',config=str(package/'config/task1.yaml'))
            module.build(context)
            cfg=yaml.safe_load((Path(temp)/'single_nav2.yaml').read_text())
            controller=cfg['controller_server']['ros__parameters']['FollowPath']
            self.assertEqual(controller['desired_linear_vel'],.15)
            self.assertEqual(controller['rotate_to_heading_angular_vel'],.4)
            self.assertEqual(controller['approach_velocity_scaling_dist'],.25)
            self.assertTrue(controller['use_collision_detection'])

    def test_surface_viewpoints_need_turning_space_but_routes_can_use_narrow_space(self):
        grid=np.zeros((70,70),dtype=int)
        grid[[0,-1],:]=100;grid[:,[0,-1]]=100
        goals=coverage_goals(grid,.1,(0.,0.),(3.5,3.5,0.),[],clearance=.32,
                             viewpoint_clearance=.6,segment_length=1.4)
        self.assertTrue(goals)
        for goal in goals:
            self.assertGreaterEqual(clearance_at(grid,.1,(0.,0.),(goal['frontier_x'],goal['frontier_y'])),.6)

    def test_frontier_goal_stays_on_safe_axle_cell_after_chassis_conversion(self):
        from edgeai_autonomy.geometry import incremental_goals
        from edgeai_autonomy.drive_odometry import axle_goal
        safe=np.ones((20,20),dtype=bool)
        safe[:,15:]=False
        target={'x':1.45,'y':1.05,'yaw':0.,'score':1.}
        for heading in (0.,np.pi/2,np.pi,-np.pi/2):
            target['yaw']=heading
            goal=incremental_goals(safe,(10,5),.1,(0.,0.),(.55,1.05,0.),[],[target],
                                   segment_length=2.,axle_offset=.0875)[0]
            ax,ay=axle_goal(goal['x'],goal['y'],goal['yaw'])
            np.testing.assert_allclose([ax,ay],[1.45,1.05])
            self.assertTrue(safe[int(ay/.1),int(ax/.1)])

    def test_committed_axle_destination_does_not_drift_on_replanning(self):
        grid=np.zeros((50,50),dtype=int)
        target={'x':3.45,'y':2.05,'yaw':0.,'score':1.}
        pose=(.55,2.05,0.)
        for _ in range(3):
            goal=committed_goal(grid,.1,(0.,0.),pose,target,clearance=.4,
                                segment_length=1.4,axle_offset=.0875)[0]
            self.assertEqual((goal['frontier_x'],goal['frontier_y']),(3.45,2.05))
            pose=(goal['x'],goal['y'],goal['yaw'])
            if goal['final_viewpoint']:break
        self.assertTrue(goal['final_viewpoint'])
        self.assertAlmostEqual(goal['x']+.0875,3.45)

    def test_task1_planner_encloses_padded_rotation(self):
        from edgeai_autonomy.motion_safety import REAR, HALF_WIDTH, SAFETY_MARGIN, AXLE_X
        cfg=yaml.safe_load((Path(get_package_share_directory('edgeai_autonomy'))/'config/task1.yaml').read_text())
        self.assertGreaterEqual(cfg['global_planner_radius_m'],np.hypot(REAR+AXLE_X,HALF_WIDTH)+SAFETY_MARGIN)
        self.assertGreaterEqual(cfg['exploration_clearance_m'],cfg['global_planner_radius_m'])

    def test_surface_survey_can_start_in_place_when_not_yet_observed(self):
        grid=np.zeros((30,30),dtype=int);grid[[0,-1],:]=100;grid[:,[0,-1]]=100
        robot=(.75,.75,0.)
        goals=coverage_goals(grid,.05,(0.,0.),robot,[],clearance=.4,
            viewpoint_clearance=.55,visited_radius=1.,allow_stationary=True)
        self.assertTrue(goals)
        self.assertTrue(any(np.hypot(g['x']-robot[0],g['y']-robot[1])<.6 for g in goals))
        self.assertEqual(coverage_goals(grid,.05,(0.,0.),robot,[robot[:2]],clearance=.4,
            viewpoint_clearance=.55,visited_radius=1.,allow_stationary=True),[])
