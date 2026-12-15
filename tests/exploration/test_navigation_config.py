"""No ROS processes: check composition, isolation and actual launcher generation."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT/'src/edgeai_navigation/config'
sys.path.insert(0, str(ROOT/'src/edgeai_navigation/scripts'))
from navigation_config import load_navigation, configure_collision_footprint


class NavigationConfig(unittest.TestCase):
    def test_collision_regions_follow_actual_body_without_padding_or_warning_distance(self):
        config = load_navigation(CONFIG, 'rpp')
        local = config['local_costmap']['local_costmap']['ros__parameters']
        monitor = config['collision_monitor']['ros__parameters']['DirectionalApproach']
        original_limits = {k:monitor[k] for k in ('action_type','time_before_collision','simulation_time_step','min_points')}
        self.assertEqual(monitor['action_type'], 'approach')
        self.assertNotIn('linear_limit', monitor)
        self.assertNotIn('angular_limit', monitor)
        for footprint in (local['footprint'], '[[0.2,0.12],[-0.4,0.12],[-0.4,-0.12],[0.2,-0.12]]'):
            local.update(footprint=footprint, footprint_padding=.1)
            configure_collision_footprint(config)
            body = yaml.safe_load(footprint)
            monitor = config['collision_monitor']['ros__parameters']['DirectionalApproach']
            front, rear = max(p[0] for p in body), min(p[0] for p in body)
            for name, bounds in (('forward',(0.,front)),('reverse',(rear,0.)),('rotation',(rear,front))):
                points = yaml.safe_load(monitor[name]['points'])
                self.assertEqual((min(p[0] for p in points),max(p[0] for p in points)),bounds)
                self.assertEqual((min(p[1] for p in points),max(p[1] for p in points)),
                                 (min(p[1] for p in body),max(p[1] for p in body)))
            self.assertEqual(yaml.safe_load(monitor['rotation']['points']),body)
            # Half-body regions only for near-straight motion; turning translation sweeps
            # the far end of the body, so it must fall through to the full-body region.
            for name in ('forward','reverse'):
                self.assertLessEqual(max(abs(monitor[name]['theta_min']),abs(monitor[name]['theta_max'])),.2)
            self.assertEqual(monitor['velocity_polygons'][-1],'rotation')
            self.assertEqual((monitor['rotation']['theta_min'],monitor['rotation']['theta_max']),(-1000.,1000.))
            self.assertEqual({k:monitor[k] for k in original_limits}, original_limits)

    def test_namespace_preserves_localization_tuning(self):
        from fleet_config import namespaced_config
        config = load_navigation(CONFIG, 'rpp')
        tuning = dict(update_min_d=.12, update_min_a=.15,
                      transform_tolerance=.4, save_pose_rate=.8)
        config['amcl']['ros__parameters'].update(tuning)
        for robot in ('robot1', 'robot2', 'robot3'):
            params = namespaced_config(config, robot)['amcl']['ros__parameters']
            for key, value in tuning.items():
                self.assertEqual(params[key], value)

    def test_recovery_view_excludes_static_without_removing_navigation_static(self):
        for controller in ('rpp', 'dwb', 'mppi'):
            config = load_navigation(CONFIG, controller)
            local = config['local_costmap']['local_costmap']['ros__parameters']
            self.assertIn('static_layer', local['plugins'])
            self.assertIn('inflation_layer', local['plugins'])
            recovery = config['recovery_costmap']['recovery_costmap']['ros__parameters']
            self.assertNotIn('static_layer', recovery['plugins'])
            self.assertNotIn('inflation_layer', recovery['plugins'])
            self.assertIn('obstacle_layer', recovery['plugins'])
            self.assertEqual(recovery['footprint'], local['footprint'])
            self.assertEqual(recovery['footprint_padding'], local['footprint_padding'])
            self.assertEqual(config['behavior_server']['ros__parameters']['local_costmap_topic'],
                             'recovery_costmap/costmap_raw')

    def test_depth_and_peer_bodies_are_shared_by_local_and_recovery(self):
        from fleet_config import configure_peer_costmaps, namespaced_config
        for depth in (False, True):
            config = load_navigation(CONFIG, 'rpp', depth_obstacles=depth)
            robots = ['robot1', 'robot2', 'robot3', 'robot4']
            for robot in robots:
                derived = namespaced_config(config, robot)
                configure_peer_costmaps(derived, robot, {'enabled': True}, robots)
                global_map = derived['global_costmap']['global_costmap']['ros__parameters']
                self.assertEqual(sum(p.startswith('peer_footprint') for p in global_map['plugins']), 3)
                for name in ('local_costmap', 'recovery_costmap'):
                    grid = derived[name][name]['ros__parameters']
                    peers=[p for p in grid['plugins'] if p.startswith('peer_footprint')]
                    self.assertEqual(len(peers),3)
                    self.assertEqual({grid[p]['pose_topic'] for p in peers},
                        {'/cooperative_rescue/peer_pose/'+r for r in robots if r!=robot})
                    for peer in peers:
                        self.assertEqual(grid[peer]['path_cost'],0)
                        self.assertEqual(grid[peer]['padding_m'],global_map['footprint_padding'])
                        if 'inflation_layer' in grid['plugins']:
                            self.assertLess(grid['plugins'].index(peer),grid['plugins'].index('inflation_layer'))
                    self.assertEqual('depth_layer' in grid['plugins'], depth)
                    if depth:
                        self.assertEqual(grid['depth_layer']['depth']['topic'], '/'+robot+'/camera/obstacle_points')

    def test_components_keep_fleet_scope_backend_remaps_and_child_costmap_parameters(self):
        import importlib.util
        from unittest.mock import patch
        from launch import LaunchContext
        from launch_ros.actions import SetParameter
        from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
        spec = importlib.util.spec_from_file_location('managed_navigation',
            ROOT/'src/edgeai_navigation/launch/managed_navigation.launch.py')
        module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        params = load_navigation(CONFIG, 'rpp')
        params['navigation_launch']['ros__parameters']['optional_servers'] = ['smoother_server']
        # 组合模式默认关闭；本测试专门覆盖组合路径。
        params['navigation_launch']['ros__parameters']['use_composition'] = True
        params['navigation_launch']['ros__parameters']['use_intra_process_comms'] = True
        with tempfile.TemporaryDirectory() as tmp:
            filename = Path(tmp)/'nav.yaml';filename.write_text(yaml.safe_dump(params))
            for robot in ('robot1', 'robot2', 'robot3'):
                context = LaunchContext()
                context.launch_configurations.update(ros_namespace='/'+robot,
                    ros_remaps=[('/tf','/tf'), ('navigate_to_pose','/'+robot+'/navigation_backend/navigate_to_pose')])
                SetParameter('use_sim_time', True).execute(context)
                with patch.object(module, 'ComposableNodeContainer') as container:
                    module.navigation_nodes(params, str(filename), robot, 'true')
                settings = container.call_args.kwargs
                self.assertEqual(settings['executable'], 'component_container_isolated')
                # Child costmaps consume process-wide YAML, not only parent overrides.
                self.assertTrue(settings['parameters'])
                requests = [get_composable_node_load_request(c, context)
                            for c in settings['composable_node_descriptions']]
                self.assertTrue(all(r.node_namespace=='/'+robot+('/recovery_costmap' if
                    r.node_name=='recovery_costmap' else '') for r in requests))
                self.assertTrue(all('/tf:=/tf' in r.remap_rules for r in requests))
                bt = next(r for r in requests if r.node_name=='bt_navigator')
                self.assertIn('navigate_to_pose:=/'+robot+'/navigation_backend/navigate_to_pose', bt.remap_rules)
                controller = next(r for r in requests if r.node_name=='controller_server')
                self.assertIn('cmd_vel:=cmd_vel_nav', controller.remap_rules)
                self.assertTrue(any(p.name=='use_intra_process_comms' and p.value.bool_value
                                    for p in controller.extra_arguments))
                manager = next(r for r in requests if r.node_name=='lifecycle_manager_navigation')
                managed = next(p.value.string_array_value for p in manager.parameters if p.name=='node_names')
                self.assertEqual(set(managed), {r.node_name for r in requests
                                 if r.node_name not in ('lifecycle_manager_navigation','lifecycle_manager_recovery')})
                recovery_manager = next(r for r in requests if r.node_name=='lifecycle_manager_recovery')
                self.assertEqual(list(next(p.value.string_array_value for p in recovery_manager.parameters
                                      if p.name=='node_names')), ['recovery_costmap/recovery_costmap'])

    def test_network_rviz_keeps_maps_but_sensor_streams_are_optional_and_small_queued(self):
        with tempfile.TemporaryDirectory() as tmp:
            nav = Path(tmp)/'nav.yaml';nav.write_text(yaml.safe_dump(load_navigation(CONFIG, 'rpp')))
            output = Path(tmp)/'fleet.rviz'
            subprocess.run([sys.executable, str(ROOT/'scripts/ros/prepare_session_rviz.py'),
                str(ROOT/'src/edgeai_exploration/rviz/exploration.rviz'), str(output), 'false', 'rpp', str(nav)],
                env=dict(os.environ, EDGEAI_ROBOT_NAMES='robot1,robot2,robot3',
                         EDGEAI_MISSION_ROBOT_COUNT='3', EDGEAI_JOINT_MAPPING='true'), check=True)
            displays = yaml.safe_load(output.read_text())['Visualization Manager']['Displays']
            groups = [d for d in displays if d['Class']=='rviz_common/Group']
            self.assertEqual(len(groups), 3)
            for group in groups:
                for d in group['Displays']:
                    if d['Class'] in ('rviz_default_plugins/Image','rviz_default_plugins/PointCloud2',
                                      'rviz_default_plugins/LaserScan'):
                        self.assertEqual(d['Topic']['Reliability Policy'], 'Best Effort')
                        self.assertEqual(d['Topic']['Depth'], 1)
                        if d['Class']!='rviz_default_plugins/LaserScan':self.assertFalse(d['Enabled'])
            grid = next(d for d in displays if d.get('Topic',{}).get('Value')=='/map')
            self.assertEqual(grid['Topic']['Durability Policy'], 'Transient Local')
            self.assertEqual(grid['Topic']['Reliability Policy'], 'Reliable')

    def test_global_dynamic_obstacles_merge_before_shared_inflation(self):
        from fleet_config import namespaced_config
        for controller in ('rpp','dwb','mppi'):
            config=load_navigation(CONFIG,controller)
            for namespace,derived in [('',config),('robot2',namespaced_config(config,'robot2'))]:
                params=derived['global_costmap']['global_costmap']['ros__parameters']
                self.assertEqual(params['plugins'],['static_layer','obstacle_layer','peer_footprint','inflation_layer'])
                self.assertEqual(params['obstacle_layer']['combination_method'],1)
                scan=params['obstacle_layer']['scan']
                self.assertEqual(scan['topic'],'/robot2/scan' if namespace else '/scan')
                self.assertTrue(scan['marking']);self.assertTrue(scan['clearing'])

    def test_common_config_has_no_controller_tuning(self):
        common = yaml.safe_load((CONFIG/'nav2_common.yaml').read_text())
        self.assertNotIn('FollowPath', common['controller_server']['ros__parameters'])
        for controller in ('dwb', 'rpp', 'mppi'):
            config = load_navigation(CONFIG, controller)
            follow = config['controller_server']['ros__parameters']['FollowPath']
            if controller == 'dwb':
                self.assertIn('critics', follow)
                self.assertNotIn('lookahead_dist', follow)
            elif controller == 'rpp':
                self.assertNotIn('critics', follow)
                self.assertIn('lookahead_dist', follow)
            else:
                self.assertEqual(follow['plugin'], 'nav2_mppi_controller::MPPIController')
                self.assertNotIn('vx_samples', follow)

    def test_profiles_do_not_mutate_next_load(self):
        safe = load_navigation(CONFIG, 'dwb')
        safe['controller_server']['ros__parameters']['FollowPath']['max_vel_x'] = 999
        self.assertNotEqual(load_navigation(CONFIG)['controller_server']['ros__parameters']['FollowPath']['max_vel_x'], 999)
        for retired in ('baseline', 'safe', 'conservative'):
            with self.assertRaises(ValueError): load_navigation(CONFIG, 'dwb', retired)
        for args in [('unknown','rectangle'), ('dwb','unknown')]:
            with self.assertRaises(ValueError):
                load_navigation(CONFIG, *args)

    def test_launcher_generates_all_profiles_without_starting_ros(self):
        generator = ROOT/'scripts/ros/prepare_navigation_runtime.py'
        cases = [(profile, controller, 'navfn')
                 for profile in ('rectangle',)
                 for controller in ('dwb', 'rpp', 'mppi')]
        try:
            from ament_index_python.packages import get_package_share_directory
            get_package_share_directory('nav2_smac_planner')
        except (ImportError, LookupError):
            pass
        else:
            cases += [('rectangle', controller, 'lattice') for controller in ('dwb', 'rpp', 'mppi')]
        for profile, controller, planner in cases:
            with self.subTest(profile=profile, controller=controller, planner=planner), tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp)/'nav2-runtime.yaml'
                env = dict(os.environ, EDGEAI_CONTROLLER=controller, EDGEAI_NAV_PROFILE=profile,
                           EDGEAI_GLOBAL_PLANNER=planner,
                           EDGEAI_RESCUE_CONFIG=str(ROOT/'src/edgeai_mission/config/single_rescue.yaml'))
                for key in ('EDGEAI_MOTION_ABLATION', 'EDGEAI_POINT_TEST_PARAMS'):
                    env.pop(key, None)
                subprocess.run([sys.executable, str(generator), str(CONFIG/'nav2_common.yaml'), str(output)],
                               env=env, check=True)
                config = yaml.safe_load(output.read_text())
                control = config['controller_server']['ros__parameters']
                self.assertEqual(set(control['controller_plugins']),
                                 {'FollowPath','FollowPathHeading','FollowPathRescue',
                                  'FollowPathFrontier','FollowPathCooperative'})
                primary = control['FollowPath'].get('primary_controller', control['FollowPath']['plugin'])
                expected = {'dwb':'dwb_core::DWBLocalPlanner',
                            'rpp':'edgeai_navigation::MatchedRPP',
                            'mppi':'nav2_mppi_controller::MPPIController'}[controller]
                self.assertEqual(primary, expected)
                if controller=='rpp':
                    self.assertTrue(output.with_name('motion-limits.json').is_file())
                    smooth=config['velocity_smoother']['ros__parameters']
                    for name in control['controller_plugins']:
                        follow=control[name]
                        self.assertLessEqual(follow['motion_angular_limit'],smooth['max_velocity'][2])
                        self.assertLessEqual(follow['motion_reverse_limit'],-smooth['min_velocity'][0])
                if planner == 'lattice':
                    self.assertEqual(config['planner_server']['ros__parameters']['GridBased']['plugin'],
                                     'edgeai_navigation::XYLatticePlanner')
                    planners = config['planner_server']['ros__parameters']
                    for name in ('GridBased', 'GridBasedFrontier'):
                        self.assertEqual(planners[name]['heading_search_budget_s'], 10.0)
                        self.assertEqual(planners[name]['goal_heading_count'], 4)
                        self.assertEqual(planners[name]['max_planning_time'], 5.0)
                    self.assertNotIn('heading_search_budget_s', planners['GridBasedHeading'])
                    self.assertIn('footprint', config['global_costmap']['global_costmap']['ros__parameters'])


if __name__ == '__main__':
    unittest.main()
