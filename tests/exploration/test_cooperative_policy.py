from pathlib import Path
import sys
import math
import tempfile
from types import SimpleNamespace as Obj
import unittest
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_navigation/scripts'))
from edgeai_tasks.cooperative_policy import compose, relative, JointDwell, parking_pairs, rescue_yaw_error
from fleet_config import namespaced_config
from goal_policy import managed_trees


class CooperativePolicy(unittest.TestCase):
    def test_midterm_spawns_allow_full_body_rotation(self):
        import xml.etree.ElementTree as ET
        config=ROOT/'src/edgeai_simulation/config'
        fleet=yaml.safe_load((config/'robots_midterm.yaml').read_text())
        navigation=yaml.safe_load((ROOT/'src/edgeai_navigation/config/nav2_common.yaml').read_text())
        body=navigation['global_costmap']['global_costmap']['ros__parameters']
        import json
        radius=max(math.hypot(abs(x)+body['footprint_padding'],abs(y)+body['footprint_padding'])
                   for x,y in json.loads(body['footprint']))
        poses=[r['pose'] for r in fleet['robots'][:fleet['robot_count']]]
        world=ET.parse(ROOT/'src/edgeai_simulation/worlds/midterm.sdf').getroot().find('world')
        for pose in poses:
            x,y=pose[:2]
            for model in world.findall('model'):
                if model.get('name')=='ground_plane':continue
                size=model.find('link/collision/geometry/box/size')
                if size is None:continue
                mx,my,*_=map(float,model.findtext('pose','0 0 0 0 0 0').split())
                sx,sy,*_=map(float,size.text.split())
                clearance=math.hypot(max(abs(x-mx)-sx/2,0),max(abs(y-my)-sy/2,0))
                self.assertGreater(clearance,radius,model.get('name'))
        for i,a in enumerate(poses):
            for b in poses[i+1:]:self.assertGreater(math.dist(a[:2],b[:2]),2*radius)

    def test_explicit_three_robot_group_requires_simultaneous_dwell(self):
        dwell=JointDwell(.7,2.,max_gap=1.,robot_count=3)
        self.assertFalse(dwell.update(0.,[.4,.5]))
        self.assertFalse(dwell.update(1.,[.4,.5,.6]))
        self.assertFalse(dwell.update(2.,[.4,.5,.6]))
        self.assertTrue(dwell.update(3.,[.4,.5,.6]))
        self.assertFalse(dwell.update(4.,[.4,.5,.8]))

    def test_rescue_heading_uses_target_coordinates_and_wraps(self):
        self.assertAlmostEqual(rescue_yaw_error([0,0,-math.pi],dict(x=-1.,y=0.,yaw=1.)),0.)
        self.assertAlmostEqual(rescue_yaw_error([0,0,-math.pi+.3],dict(x=-1.,y=0.)),.3)
        self.assertAlmostEqual(rescue_yaw_error([0,0,-math.pi/2],dict(x=0.,y=-1.)),0.)

    def test_diagonal_parking_heading_faces_target_before_collision_checks(self):
        from types import SimpleNamespace as NS
        grid=NS(data=[0]*10000,info=NS(width=100,height=100,resolution=.05,origin=NS(position=NS(x=-2.,y=-2.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
        target=dict(x=0.,y=0.,yaw=0.)
        body=[(-.3125,-.165),(.1125,-.165),(.1125,.165),(-.3125,.165)]
        pairs=parking_pairs(grid,target,body,dict(radius_m=.7,position_margin_m=.15,min_separation_m=.7))
        for pair in pairs:
            for pose in pair:self.assertAlmostEqual(rescue_yaw_error(pose,target),0.)

    def test_configured_wider_parking_pair_retains_rescue_margin(self):
        info=Obj(resolution=.05,width=120,height=120,origin=Obj(position=Obj(x=0.,y=0.),orientation=Obj(x=0.,y=0.,z=0.,w=1.)))
        grid=Obj(info=info,data=[0]*14400)
        config=yaml.safe_load((ROOT/'src/edgeai_mission/config/cooperative_rescue.yaml').read_text())
        footprint=[[.1125,.165],[-.3125,.165],[-.3125,-.165],[.1125,-.165]]
        pairs=parking_pairs(grid,dict(x=3.,y=3.,yaw=0.),footprint,config)
        self.assertTrue(pairs)
        for a,b in pairs:
            self.assertGreaterEqual(math.dist(a[:2],b[:2]),config['min_separation_m'])
            for p in (a,b):self.assertLessEqual(math.dist(p[:2],[3.,3.]),.550001)
        config['parking_radii_m']=[.4]
        config['min_separation_m']=.65
        pairs=parking_pairs(grid,dict(x=3.,y=3.,yaw=0.),footprint,config)
        self.assertTrue(pairs)
        self.assertTrue(all(abs(math.dist(p[:2],[3.,3.])-.4)<1e-6 for pair in pairs for p in pair))

    def test_relative_initialization_uses_starting_robot_frame(self):
        pose=compose([.45,.55,math.pi/2],[0.,-.60,0.])
        self.assertAlmostEqual(pose[0],1.05)
        self.assertAlmostEqual(pose[1],.55)
        # Propagating through current odometry recovers the original relative prior.
        current=compose(pose,[.4,.1,.3])
        self.assertAlmostEqual(compose(current,relative([.4,.1,.3],[0,0,0]))[0],pose[0])

    def test_joint_time_resets_when_either_robot_exits_or_data_invalid(self):
        dwell=JointDwell(.7,1.)
        for t in (0,.25,.5):self.assertFalse(dwell.update(t,[.5,.6]))
        self.assertFalse(dwell.update(.75,[.5,.8]))
        for t in (1.,1.25,1.5,1.75):self.assertFalse(dwell.update(t,[.5,.6]))
        self.assertTrue(dwell.update(2.,[.5,.6]))
        self.assertFalse(dwell.update(2.25,[.5,.6],False))
        self.assertIsNone(dwell.start)

    def test_clock_rewind_and_missing_robot_reset_joint_time(self):
        dwell=JointDwell(.7,1.)
        dwell.update(5.,[.5,.5]);dwell.update(5.25,[.5,.5])
        self.assertFalse(dwell.update(4.,[.5,.5]))
        self.assertIsNone(dwell.start)
        self.assertFalse(dwell.update(4.25,[.5]))
        self.assertFalse(dwell.update(5.5,[.5,.5]))

    def test_namespace_keeps_shared_map_and_isolates_scans_frames_and_bt(self):
        source=yaml.safe_load((ROOT/'src/edgeai_navigation/config/nav2_common.yaml').read_text())
        original=source['bt_navigator']['ros__parameters']['robot_base_frame']
        config=namespaced_config(source,'robot2')
        self.assertEqual(config['bt_navigator']['ros__parameters']['robot_base_frame'],'robot2/base_footprint')
        self.assertEqual(config['bt_navigator']['ros__parameters']['odom_topic'],'/robot2/odom')
        self.assertEqual(config['amcl']['ros__parameters']['map_topic'],'/map')
        self.assertEqual(source['bt_navigator']['ros__parameters']['robot_base_frame'],original)
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory);(p/'nav2-runtime.yaml').write_text(yaml.safe_dump(config))
            trees=managed_trees(ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml',p)
            self.assertIn('robot_frame="robot2/base_footprint"',Path(trees['rescue']).read_text())

    def test_parking_pair_stays_in_circle_and_avoids_unknown_cells(self):
        info=Obj(resolution=.05,width=120,height=120,origin=Obj(position=Obj(x=0.,y=0.),orientation=Obj(x=0.,y=0.,z=0.,w=1.)))
        grid=Obj(info=info,data=[0]*14400)
        config=dict(radius_m=.7,position_margin_m=.1,min_separation_m=.65)
        footprint=[[.1125,.165],[-.3125,.165],[-.3125,-.165],[.1125,-.165]]
        pairs=parking_pairs(grid,dict(x=3.,y=3.,yaw=0.),footprint,config)
        self.assertTrue(pairs)
        self.assertTrue(all(math.dist(p[:2],[3.,3.])<=.600001 for pair in pairs for p in pair))
        grid.data=[-1]*14400
        with self.assertRaisesRegex(ValueError,'No clear'):parking_pairs(grid,dict(x=3.,y=3.,yaw=0.),footprint,config)


if __name__=='__main__':unittest.main()
