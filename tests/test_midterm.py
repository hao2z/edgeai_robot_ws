import math
import tempfile
from pathlib import Path
import unittest
import importlib.util
import yaml
from launch import LaunchContext
from ament_index_python.packages import get_package_share_directory
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image
from edgeai_autonomy.fleet import peer_scan
from builtin_interfaces.msg import Time
from edgeai_autonomy.midterm_scene import TARGETS, BOXES, SPAWNS, SINGLE_SPAWN, generate_world
from edgeai_autonomy.midterm import prepare_map
from edgeai_autonomy.midterm_policy import ContinuousHold, parking_candidates
from edgeai_autonomy.acceptance import collision_polygons, rectangle, polygon_distance


class MidtermTests(unittest.TestCase):
    def test_failed_transit_goal_is_not_selected_again(self):
        from edgeai_autonomy.geometry import incremental_goals
        safe=np.ones((80,80),dtype=bool)
        candidates=[{'x':2.,'y':1.,'yaw':0.,'score':2.},
                    {'x':1.,'y':2.,'yaw':math.pi/2,'score':1.}]
        first=incremental_goals(safe,(20,20),.05,(0,0),(1.,1.),[],candidates)[0]
        alternatives=incremental_goals(safe,(20,20),.05,(0,0),(1.,1.),
                                      [(first['x'],first['y'])],candidates)
        self.assertTrue(alternatives)
        self.assertEqual(alternatives[0]['frontier_y'],2.)
        self.assertGreaterEqual(math.dist((first['x'],first['y']),
                                         (alternatives[0]['x'],alternatives[0]['y'])),.45)

    def test_both_robots_must_stay_inside_for_full_ten_seconds(self):
        hold=ContinuousHold(.7)
        for tick in range(99):self.assertFalse(hold.update(tick/10,[.4,.6]))
        self.assertFalse(hold.update(9.9,[.4,.71]))
        for tick in range(100,200):self.assertFalse(hold.update(tick/10,[.4,.6]))
        self.assertTrue(hold.update(20.,[.4,.6]))

    def test_missing_samples_or_invalid_localization_reset_hold(self):
        for invalid in ('gap','localization','clock'):
            rule=ContinuousHold(.5)
            for tick in range(99):rule.update(tick/10,[.4])
            if invalid=='gap':self.assertFalse(rule.update(11.,[.4]))
            elif invalid=='clock':self.assertFalse(rule.update(1.,[.4]))
            else:self.assertFalse(rule.update(9.9,[.4],False))
            self.assertIsNone(rule.since)

    def test_observation_standoff_keeps_viewpoint_in_front_of_marker_wall(self):
        from edgeai_autonomy.geometry import observation_goals
        grid=np.zeros((100,100),dtype=int)
        grid[[0,-1],:]=100;grid[:,[0,-1]]=100
        grid[61:64,:45]=100
        hint={'id':1,'position':[1.,4.1,.35],'normal':[0.,-1.,0.]}
        goals=observation_goals(grid,.05,(0,0),(2.8,3.8),[],[hint],clearance=.32,standoff=.65)
        self.assertTrue(goals)
        self.assertGreater(goals[0]['frontier_y'],3.2)
        self.assertLess(goals[0]['frontier_y'],4.1)

    def test_nearby_observation_retains_final_marker_facing_heading(self):
        from edgeai_autonomy.geometry import observation_goals
        grid=np.zeros((100,100),dtype=int)
        grid[[0,-1],:]=100;grid[:,[0,-1]]=100
        hint={'id':1,'position':[2.,3.,.35],'normal':[0.,-1.,0.]}
        goals=observation_goals(grid,.05,(0,0),(2.2,2.4),[],[hint],clearance=.32,standoff=.65)
        self.assertTrue(goals)
        self.assertTrue(goals[0]['final_viewpoint'])
        self.assertLess(math.dist((2.2,2.4),(goals[0]['x'],goals[0]['y'])),.45)
        self.assertAlmostEqual(goals[0]['yaw'],math.atan2(3.-goals[0]['y'],2.-goals[0]['x']))

    def test_truth_evaluation_detects_false_loop_closure_in_rotated_map(self):
        from edgeai_autonomy.midterm import slam_position_errors
        trace=[{'time':0.,'robots':{'robot1':[.7,.5,math.pi/2]}},
               {'time':1.,'robots':{'robot1':[.7,1.5,math.pi/2]}}]
        self.assertLess(max(slam_position_errors(trace,[(0.,0.,0.,0.),(1.,1.,0.,0.)])),1e-9)
        self.assertAlmostEqual(max(slam_position_errors(trace,[(0.,0.,0.,0.),(1.,3.8,0.,0.)])),2.8)

    def test_mapping_requires_both_ids_and_preserves_practice_mode(self):
        from types import SimpleNamespace
        from edgeai_autonomy.mission import Mission
        state=SimpleNamespace(config={'required_marker_ids':[1,2]},targets=[{'id':1}])
        self.assertFalse(Mission.targets_ready(state))
        state.targets.append({'id':2})
        self.assertTrue(Mission.targets_ready(state))
        state.config={};state.targets=[{'id':7}]
        self.assertTrue(Mission.targets_ready(state))
        state.targets=[]
        self.assertFalse(Mission.targets_ready(state))

    def test_nonfinite_hold_samples_cannot_pass(self):
        for bad in (float('nan'), float('inf'), -1.):
            rule=ContinuousHold(.7)
            self.assertFalse(rule.update(0.,[.4]))
            self.assertFalse(rule.update(.1,[bad]))
            self.assertIsNone(rule.since)

    def test_peer_footprint_rays_use_shared_map_and_own_heading(self):
        own={'x':0.,'y':0.,'yaw':0.};peer={'x':1.,'y':0.,'yaw':0.}
        scan=peer_scan(own,peer,Time())
        self.assertAlmostEqual(scan.ranges[180],.695,places=5)
        self.assertTrue(math.isinf(scan.ranges[0]))
        own['yaw']=math.pi
        self.assertAlmostEqual(peer_scan(own,peer,Time()).ranges[0],.695,places=5)
        own['yaw']=0.;peer['yaw']=math.pi/2
        self.assertAlmostEqual(peer_scan(own,peer,Time()).ranges[180],.75,places=5)

    def test_costmaps_subscribe_to_each_robot_actual_sensor_topics(self):
        path=Path(get_package_share_directory('edgeai_autonomy'))/'launch/midterm_navigation.launch.py'
        spec=importlib.util.spec_from_file_location('midterm_nav_test',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as temp:
            for name in ('','robot1','robot2'):
                context=LaunchContext();context.launch_configurations.update(robot_namespace=name,output=temp,map='/tmp/prepared.yaml')
                module.build(context)
                config=yaml.safe_load((Path(temp)/f'{name or "single"}_nav2.yaml').read_text())
                if name:config=config[name]
                from edgeai_autonomy.drive_odometry import axle_goal
                self.assertEqual(config['amcl']['ros__parameters']['base_frame_id'],'drive_axle')
                spawn=SPAWNS[1 if name=='robot2' else 0]
                initial=config['amcl']['ros__parameters']['initial_pose']
                np.testing.assert_allclose([initial['x'],initial['y']],axle_goal(*spawn))
                self.assertEqual(config['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance'],.025)
                prefix='/'+name if name else ''
                for kind,layer in [('local_costmap','voxel_layer'),('global_costmap','obstacle_layer')]:
                    params=config[kind][kind]['ros__parameters']
                    self.assertTrue(params['use_sim_time'])
                    self.assertEqual(params[layer]['scan']['topic'],prefix+'/scan')
                    if name:self.assertEqual(params['plugins'],['static_layer','inflation_layer'])
                    self.assertEqual(params['static_layer']['map_topic'],prefix+'/map')

    def test_scene_and_safe_rescue_parking(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);world=generate_world(root/'midterm.sdf');prepare_map(world,root)
            tree=ET.parse(world).getroot().find('world')
            for marker,target in TARGETS.items():
                pose=list(map(float,tree.find(f"model[@name='marker_{marker}']/pose").text.split()))
                self.assertEqual(pose[:3],target['center']+[.35])
                support=tree.find(f"model[@name='stand_{marker}']")
                z=float(support.find('pose').text.split()[2])
                height=float(support.find('link/collision/geometry/box/size').text.split()[2])
                self.assertLessEqual(z+height/2, .35-.214/2)
            grid=np.where(np.array(Image.open(root/'prepared.pgm'))[::-1]<128,100,0)
            from scipy.ndimage import distance_transform_edt
            from edgeai_autonomy.drive_odometry import axle_goal
            from edgeai_autonomy.midterm_policy import GLOBAL_PLANNER_RADIUS
            clearance=distance_transform_edt(grid==0)*.025
            obstacles=collision_polygons(world)
            for marker,count in [(1,1),(2,2)]:
                plans=parking_candidates(grid,.025,(-.2,-.2),TARGETS[marker],count)
                self.assertTrue(plans)
                for plan in plans:
                    for p in plan:
                        col,row=np.floor((np.asarray(axle_goal(*p))+.2)/.025).astype(int)
                        self.assertGreaterEqual(clearance[row,col],GLOBAL_PLANNER_RADIUS+.05)
                        self.assertLess(math.dist(p[:2],TARGETS[marker]['center']),TARGETS[marker]['radius'])
                        self.assertTrue(all(polygon_distance(rectangle(*p,.44,.34,offset_x=-.005),o)>0 for o in obstacles))
                    if count==2:self.assertGreater(polygon_distance(rectangle(*plan[0],.44,.34),rectangle(*plan[1],.44,.34)),0)
            for spawn in [*SPAWNS, SINGLE_SPAWN]:
                body=rectangle(*spawn,.44,.34,offset_x=-.005)
                self.assertTrue(np.all((body[:,0]>=0)&(body[:,0]<=1.4)&(body[:,1]>=0)&(body[:,1]<=1.)))
                self.assertTrue(all(polygon_distance(rectangle(*spawn,.44,.34),o)>0 for o in obstacles))

if __name__=='__main__':unittest.main()
