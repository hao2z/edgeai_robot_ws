"""Guard the non-rescue/final-rescue policy across profiles and generation."""
from copy import deepcopy
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import yaml
from itertools import product

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_navigation/scripts'))
from goal_policy import configure_controllers,CONTROLLERS
from navigation_config import load_navigation


class GoalPolicyConfig(unittest.TestCase):
    def test_cooperative_overrides_are_independent(self):
        from planner_profile import configure_lattice
        from ament_index_python.packages import get_package_share_directory
        resource=ROOT/'src/edgeai_navigation/config'
        config=load_navigation(resource,'rpp')
        control=config['controller_server']['ros__parameters']
        control['heading_goal_checker']=dict(control['general_goal_checker'])
        control['rescue_goal_checker']=dict(control['general_goal_checker'])
        configure_lattice(config,resource,get_package_share_directory('nav2_smac_planner'))
        with tempfile.TemporaryDirectory() as tmp:
            profiles=Path(tmp)/'tasks';shutil.copytree(resource/'navigation_tasks',profiles)
            inherited_reverse=control['FollowPath']['allow_reversing']
            for policy in ('position','frontier','heading','rescue'):
                path=profiles/(policy+'.yaml')
                settings=yaml.safe_load(path.read_text())
                settings['controller'].pop('allow_reversing',None)
                settings['planner'].pop('allow_reverse_expansion',None)
                path.write_text(yaml.safe_dump(settings))
            path=profiles/'cooperative.yaml';settings=yaml.safe_load(path.read_text())
            settings.update(controller=dict(allow_reversing=False,desired_linear_vel=.22),
                            planner=dict(allow_reverse_expansion=True),
                            shim=dict(angular_dist_threshold=1.2),
                            goal_checker=dict(xy_goal_tolerance=.08))
            path.write_text(yaml.safe_dump(settings));configure_controllers(config,profiles)
        planners=config['planner_server']['ros__parameters']
        self.assertFalse(control['FollowPathCooperative']['allow_reversing'])
        self.assertTrue(planners['GridBasedCooperative']['allow_reverse_expansion'])
        self.assertEqual(control['FollowPathCooperative']['angular_dist_threshold'],1.2)
        self.assertEqual(control['FollowPathRescue']['angular_dist_threshold'],1.57)
        self.assertEqual(control['FollowPathRescue']['allow_reversing'],inherited_reverse)
        for suffix in ('','Frontier','Heading'):
            self.assertTrue(planners['GridBased'+suffix]['allow_reverse_expansion'])
            self.assertEqual(control['FollowPath'+suffix]['allow_reversing'],inherited_reverse)
        self.assertIsNot(planners['GridBasedHeading'],planners['GridBasedRescue'])
        planners['GridBasedRescue']['rotation_penalty']=123.
        self.assertNotEqual(planners['GridBasedHeading']['rotation_penalty'],123.)
        self.assertEqual(control['FollowPathCooperative']['desired_linear_vel'],.22)
        self.assertNotEqual(control['FollowPathRescue']['desired_linear_vel'],.22)
        self.assertEqual(control['cooperative_goal_checker']['xy_goal_tolerance'],.08)

    def test_rpp_keeps_position_and_heading_goals_separate(self):
        config=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
        control=config['controller_server']['ros__parameters']
        control['heading_goal_checker']=dict(control['general_goal_checker'])
        control['rescue_goal_checker']=dict(control['general_goal_checker'],xy_goal_tolerance=.10)
        configure_controllers(config)
        for name in ('FollowPath','FollowPathFrontier'):
            follow=control[name]
            self.assertEqual(follow['plugin'],'nav2_rotation_shim_controller::RotationShimController')
            self.assertFalse(follow['use_rotate_to_heading'])
            self.assertTrue(follow['rotate_to_heading_once'])
            self.assertFalse(follow['rotate_to_goal_heading'])
            self.assertFalse(follow['use_path_orientations'])
            self.assertEqual(follow['angular_dist_threshold'],1.57)
            self.assertNotIn('align_start_with_shim',follow)
        for name in ('FollowPathHeading','FollowPathRescue','FollowPathCooperative'):
            self.assertEqual(control[name]['plugin'],
                             'nav2_rotation_shim_controller::RotationShimController')
            self.assertFalse(control[name]['use_rotate_to_heading'])
            self.assertTrue(control[name]['rotate_to_goal_heading'])
            self.assertTrue(control[name]['use_path_orientations'])
            self.assertEqual(control[name]['angular_dist_threshold'],1.57)
        self.assertEqual(CONTROLLERS['frontier'],'FollowPathFrontier')
        self.assertEqual(len(control['controller_plugins']),5)
        self.assertEqual(config['local_costmap']['local_costmap']['ros__parameters']['global_frame'],
                         config['global_costmap']['global_costmap']['ros__parameters']['global_frame'])
        self.assertEqual(config['behavior_server']['ros__parameters']['local_frame'],'map')

    def test_position_start_shim_can_be_disabled_independently(self):
        from motion_limits import configure_motion_limits
        resource=ROOT/'src/edgeai_navigation/config'
        config=load_navigation(resource,'rpp')
        control=config['controller_server']['ros__parameters']
        control['FollowPath']['angular_dist_threshold']=1.2
        with tempfile.TemporaryDirectory() as tmp:
            profiles=Path(tmp)/'tasks';shutil.copytree(resource/'navigation_tasks',profiles)
            path=profiles/'position.yaml';settings=yaml.safe_load(path.read_text())
            settings['align_start_with_shim']=False
            path.write_text(yaml.safe_dump(settings))
            path=profiles/'frontier.yaml';settings=yaml.safe_load(path.read_text())
            settings['shim']['rotate_to_heading_once']=False
            path.write_text(yaml.safe_dump(settings));configure_controllers(config,profiles)
        configure_motion_limits(config)
        self.assertEqual(control['FollowPath']['plugin'],'edgeai_navigation::MatchedRPP')
        self.assertNotIn('primary_controller',control['FollowPath'])
        self.assertNotIn('rotate_to_goal_heading',control['FollowPath'])
        self.assertEqual(control['FollowPathFrontier']['primary_controller'],'edgeai_navigation::MatchedRPP')
        self.assertFalse(control['FollowPathFrontier']['rotate_to_heading_once'])
        self.assertTrue(control['FollowPathRescue']['rotate_to_goal_heading'])
        self.assertEqual(control['FollowPathFrontier']['angular_dist_threshold'],1.2)
        self.assertEqual(control['FollowPathRescue']['angular_dist_threshold'],1.2)

    def test_behavior_frame_follows_costmap_when_shim_orientation_is_disabled(self):
        config=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
        control=config['controller_server']['ros__parameters']
        control['FollowPath']['use_path_orientations']=False
        control['heading_goal_checker']=dict(control['general_goal_checker'])
        control['rescue_goal_checker']=dict(control['general_goal_checker'])
        local=config['local_costmap']['local_costmap']['ros__parameters']
        local['global_frame']='odom'
        configure_controllers(config)
        self.assertEqual(config['behavior_server']['ros__parameters']['local_frame'],'odom')

    def test_lattice_reverse_does_not_depend_on_shim(self):
        config=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
        control=config['controller_server']['ros__parameters']
        control['heading_goal_checker']=dict(control['general_goal_checker'])
        control['rescue_goal_checker']=dict(control['general_goal_checker'])
        from planner_profile import configure_lattice
        from ament_index_python.packages import get_package_share_directory
        configure_lattice(config,ROOT/'src/edgeai_navigation/config',
                          get_package_share_directory('nav2_smac_planner'))
        with_shim=deepcopy(config)
        configure_controllers(with_shim)
        reference=with_shim['controller_server']['ros__parameters']
        control['FollowPath']['align_start_with_shim']=False
        configure_controllers(config)
        for policy,name in CONTROLLERS.items():
            self.assertEqual(control[name]['allow_reversing'],reference[name]['allow_reversing'])
            if policy in ('position','frontier'):
                self.assertEqual(control[name]['plugin'],
                                 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
            self.assertFalse(control[name]['use_rotate_to_heading'])

    def test_all_controller_profiles_keep_yaw_only_when_requested(self):
        for profile, controller in product(('rectangle','baseline','safe'), ('dwb','mppi')):
            with self.subTest(profile=profile,controller=controller):
                config=load_navigation(ROOT/'src/edgeai_navigation/config',controller,profile)
                control=config['controller_server']['ros__parameters']
                general=control['general_goal_checker']
                control['heading_goal_checker']=dict(general)
                control['rescue_goal_checker']=dict(general,xy_goal_tolerance=.10)
                base=control['FollowPath']
                dwb=base.get('primary_controller',base['plugin'])=='dwb_core::DWBLocalPlanner'
                critic='RotateToGoal' if dwb else 'GoalAngleCritic'
                configure_controllers(config)
                self.assertNotIn(critic,control['FollowPath']['critics'])
                self.assertIn(critic,control['FollowPathHeading']['critics'])
                self.assertIn(critic,control['FollowPathRescue']['critics'])
                if dwb:
                    self.assertEqual(control['FollowPathHeading']['xy_goal_tolerance'],general['xy_goal_tolerance'])
                    self.assertEqual(control['FollowPathRescue']['xy_goal_tolerance'],.10)

    def assert_ordinary(self,config):
        p=config['controller_server']['ros__parameters']['general_goal_checker']
        self.assertEqual(p['plugin'],'nav2_controller::PositionGoalChecker')
        self.assertNotIn('yaw_goal_tolerance',p)
        self.assertTrue(config['planner_server']['ros__parameters']['GridBased']['use_final_approach_orientation'])

    def test_all_exploration_profiles(self):
        for profile in ('rectangle','baseline','safe'):
            for controller in ('dwb','mppi','rpp'):
                with self.subTest(profile=profile,controller=controller):
                    self.assert_ordinary(load_navigation(ROOT/'src/edgeai_navigation/config',controller,profile))

    def test_generator_and_actual_launcher_runtime_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            generator=ROOT/'scripts/ros/prepare_navigation_runtime.py'
            active=Path(tmp)/'nav2-runtime.yaml'
            env=dict(os.environ,EDGEAI_CONTROLLER='dwb',EDGEAI_NAV_PROFILE='rectangle',EDGEAI_RESCUE_CONFIG=str(ROOT/'src/edgeai_mission/config/single_rescue.yaml'))
            env['EDGEAI_GLOBAL_PLANNER']='navfn'
            env.pop('EDGEAI_MOTION_ABLATION',None)
            subprocess.run([sys.executable,str(generator),str(ROOT/'src/edgeai_navigation/config/nav2_common.yaml'),
                            str(active)],env=env,check=True)
            config=yaml.safe_load(active.read_text())
            self.assert_ordinary(config)
            rescue=config['controller_server']['ros__parameters']['rescue_goal_checker']
            self.assertEqual(rescue['plugin'],'nav2_controller::StoppedGoalChecker')
            self.assertEqual(rescue['yaw_goal_tolerance'],
                             yaml.safe_load(Path(env['EDGEAI_RESCUE_CONFIG']).read_text())['yaw_tolerance_rad'])
            heading=config['controller_server']['ros__parameters']['heading_goal_checker']
            self.assertEqual(heading['plugin'],'nav2_controller::SimpleGoalChecker')
            planner=config['planner_server']['ros__parameters']
            self.assertIn('GridBasedHeading',planner['planner_plugins'])
            self.assertFalse(planner['GridBasedHeading']['use_final_approach_orientation'])
            control=config['controller_server']['ros__parameters']
            self.assertNotIn('RotateToGoal',control['FollowPath']['critics'])
            self.assertNotIn('RotateToGoal.scale',control['FollowPath'])
            for plugin,checker in [('FollowPathHeading','heading_goal_checker'),('FollowPathRescue','rescue_goal_checker')]:
                self.assertIn(plugin,control['controller_plugins'])
                self.assertIn('RotateToGoal',control[plugin]['critics'])
                self.assertEqual(control[plugin]['xy_goal_tolerance'],control[checker]['xy_goal_tolerance'])
            self.assertEqual(control['FollowPath']['xy_goal_tolerance'],control['general_goal_checker']['xy_goal_tolerance'])


if __name__=='__main__':
    unittest.main()
