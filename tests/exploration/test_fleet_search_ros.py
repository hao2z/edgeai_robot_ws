"""Fleet search proposals must preserve independent visits and shared coverage."""
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_exploration')]
from edgeai_tasks.fleet_search import FleetSearchUnits, clone_candidates, commit_candidate, missing_targets
from edgeai_tasks.search_candidates import SpatialCandidates
from edgeai_runtime.mission_fleet import fleet_layout

def test_fleet():
    return fleet_layout(False,{'robot1':[0.,0.,0.],'robot2':[0.,-.6,0.]},list({'robot1':[0.,0.,0.],'robot2':[0.,-.6,0.]})[:2])
from edgeai_tasks.exploration import AssignmentPolicy


class FleetSearchROS(unittest.TestCase):
    def test_search_uses_its_explicit_subset_instead_of_mapping_members(self):
        import rclpy
        import tempfile,json
        import yaml
        from pathlib import Path
        from edgeai_tasks.fleet_search import FleetSearchUnits
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary)
            (d/'target-search-config.yaml').write_text(yaml.safe_dump(dict(execution_timeout_s=60.)))
            c=dict(directory=str(d),fleet=test_fleet(),exploration_timeout_s=60.)
            c['fleet']['mapping_robots']=['robot1']
            c['fleet']['search_robots']=['robot2']
            c['fleet']['task_robots']['find_targets']=['robot2']
            rclpy.init()
            try:
                units=FleetSearchUnits(c)
                self.assertEqual(units.robots,('robot2',))
                self.assertEqual(c['fleet']['mapping_robots'],['robot1'])
                units.node.destroy_node()
            finally:rclpy.shutdown()

    def test_constructs_real_ros_clients_and_search_subscriptions(self):
        if os.environ.get('ROS_DOMAIN_ID','0') in ('0','86'):self.skipTest('Use an isolated domain')
        import rclpy
        rclpy.init()
        try:
            with tempfile.TemporaryDirectory() as tmp:
                settings=yaml.safe_load((ROOT/'src/edgeai_mission/config/target_search_midterm.yaml').read_text())
                (Path(tmp)/'target-search-config.yaml').write_text(yaml.safe_dump(settings))
                unit=FleetSearchUnits(dict(directory=tmp,fleet=test_fleet(),required_targets=[dict(id=1,type='single')]))
                try:
                    self.assertEqual(set(unit.nav),{'robot1','robot2'})
                    self.assertEqual(set(unit.spin),{'robot1','robot2'})
                    self.assertEqual(set(unit.heading),{'robot1','robot2'})
                    self.assertIs(unit.infos, unit.camera_coverage.infos)
                finally:unit.node.destroy_node()
        finally:rclpy.shutdown()

    def test_mapping_camera_view_is_replayed_in_fleet_search(self):
        if os.environ.get('ROS_DOMAIN_ID','0') in ('0','86'):self.skipTest('Use an isolated domain')
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.time import Time
        from sensor_msgs.msg import CameraInfo
        from edgeai_tasks.exploration import ExplorationUnits
        from edgeai_search.frustum_search import FrustumPlanner

        rclpy.init()
        try:
            with tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                config = dict(directory=tmp, fleet=test_fleet(), required_targets=[dict(id=1,type='single')])
                (root/'target-search-config.yaml').write_text(yaml.safe_dump(dict(
                    execution_timeout_s=30.,search_frustum=dict(enabled=True,record_coverage=True))))
                mapping = ExplorationUnits(config)
                try:
                    mapping.map = OccupancyGrid()
                    stamp = Time(nanoseconds=mapping.now_ns()).to_msg()
                    for parent,child,rotation in (
                        ('map','robot1/base_footprint',(0.,0.,0.,1.)),
                        ('robot1/base_footprint','robot1/optical',(-.5,.5,-.5,.5))):
                        tf=TransformStamped(child_frame_id=child)
                        tf.header.frame_id=parent;tf.header.stamp=stamp
                        q=tf.transform.rotation;q.x,q.y,q.z,q.w=rotation
                        mapping.buffer.set_transform_static(tf,'test')
                    info=CameraInfo(width=640,height=480)
                    info.header.stamp=stamp;info.header.frame_id='robot1/optical'
                    info.k=[400.,0.,320.,0.,400.,240.,0.,0.,1.]
                    mapping.camera_coverage.receive('robot1',info)
                    mapping.camera_coverage.sample()
                    mapping.camera_coverage.sample()
                    self.assertEqual(mapping.camera_coverage.sequence,1)
                    mapping._save()
                finally:
                    mapping.node.destroy_node()
                search = FleetSearchUnits(config)
                try:
                    self.assertEqual(search.camera_coverage.mapping_end,1)
                    _, pose, camera = search.camera_coverage.mapping_views[0]
                    planner=FrustumPlanner([0]*1600,40,40,.1,(-2.,-2.),[(0.,0.)],camera,
                                           dict(heights_m=[.2]),rank_sweeps=True)
                    search.planners['robot2']=planner
                    self.assertTrue(search.update_coverage('robot2'))
                    self.assertTrue(planner.covered)
                    self.assertEqual(planner.covered,planner.visible_keys(pose,camera))
                    self.assertEqual(search.coverage_cursor['robot2'],1)
                finally:
                    search.node.destroy_node()
        finally:
            rclpy.shutdown()


if __name__=='__main__':unittest.main()
