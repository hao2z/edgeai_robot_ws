"""Each action keeps a fixed arrival rule through replans and recovery."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_navigation/scripts'))
from goal_policy import managed_trees, POLICIES, CONTROLLERS


class GoalTrees(unittest.TestCase):
    def test_frontier_heading_is_a_planning_input_not_an_arrival_requirement(self):
        self.assertEqual(POLICIES['frontier'],('frontier_goal_checker','GridBasedFrontier'))
        self.assertEqual(CONTROLLERS['frontier'],'FollowPathFrontier')

    def test_fixed_plugins_preserve_recovery_tree(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        source_retry=ET.parse(source).find('.//RetryUntilSuccessful').get('num_attempts')
        with tempfile.TemporaryDirectory() as tmp:
            actual='[[0.1125,0.165],[-0.3125,0.165],[-0.3125,-0.165],[0.1125,-0.165]]'
            (Path(tmp)/'nav2-runtime.yaml').write_text(yaml.safe_dump({'local_costmap':{'local_costmap':{'ros__parameters':{'footprint':actual}}}}))
            paths=managed_trees(source,tmp)
            for policy,(checker,planner) in POLICIES.items():
                tree=ET.parse(paths[policy])
                self.assertFalse(tree.findall('.//GoalCheckerSelector'))
                self.assertFalse(tree.findall('.//PlannerSelector'))
                self.assertFalse(tree.findall('.//ControllerSelector'))
                self.assertEqual(tree.find('.//PublishActivePath/FollowPath').get('goal_checker_id'),checker)
                self.assertEqual(tree.find('.//FollowPath').get('controller_id'),CONTROLLERS[policy])
                self.assertEqual(tree.find('.//ComputePathToPose').get('planner_id'),planner)
                self.assertEqual(tree.find('.//SelectRecovery').get('controller_id'),CONTROLLERS[policy])
                self.assertEqual(tree.find('.//SelectRecovery').get('actual_footprint'),actual)
                retry=tree.find('.//RetryUntilSuccessful')
                self.assertIsNotNone(retry)
                self.assertEqual(retry.get('num_attempts'),source_retry)
                self.assertIsNotNone(retry.find('.//SelectRecovery'))
                self.assertFalse(tree.findall('.//Wait'))
                planner_help=tree.findall('.//WouldAPlannerRecoveryHelp')
                self.assertEqual(len(planner_help),2)
                self.assertIsNotNone(tree.find('.//PlannerStartOccupied'))
                guards = {condition.get('code') for condition in tree.findall('.//ScriptCondition')}
                self.assertIn('compute_path_error_code == 0', guards)
                recovery = tree.find(".//RecoveryNode[@name='NavigateRecovery']")
                self.assertEqual(recovery.get('number_of_retries'), '1' if policy == 'frontier' else '5')
                self.assertEqual('compute_path_error_code == 207 || compute_path_error_code == 208' in guards,
                                 policy == 'frontier')
                self.assertEqual('compute_path_error_code != 207 && compute_path_error_code != 208' in guards,
                                 policy == 'frontier')
                for tag in ('BackUp','Spin','RecoveryNode','ClearEntireCostmap'):
                    self.assertEqual(len(tree.findall('.//'+tag)),len(ET.parse(source).findall('.//'+tag)))

    def test_root_namespace_with_joint_mapping_tf_prefix(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp)/'nav2-runtime.yaml').write_text(yaml.safe_dump({
                'local_costmap':{'local_costmap':{'ros__parameters':{}}},
                'bt_navigator':{'ros__parameters':{'robot_base_frame':'robot1/base_footprint'}}}))
            for path in managed_trees(source,tmp,namespace='/').values():
                tree=ET.parse(path)
                self.assertEqual(tree.find('.//NavigateToPose').get('server_name'),
                                 '/navigation/yield_peer')
                for tag in ('PathNearRobot','SelectRecovery'):
                    self.assertEqual(tree.find('.//'+tag).get('robot_frame'),
                                     'robot1/base_footprint')

    def test_robot2_yielding_does_not_call_root_requester_endpoint(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp)/'nav2-runtime.yaml').write_text(yaml.safe_dump({
                'local_costmap':{'local_costmap':{'ros__parameters':{}}},
                'bt_navigator':{'ros__parameters':{'robot_base_frame':'robot2/base_footprint'}}}))
            for path in managed_trees(source,tmp,namespace="/robot2/").values():
                self.assertEqual(ET.parse(path).find('.//NavigateToPose').get('server_name'),
                                 '/robot2/navigation/yield_peer')



if __name__=='__main__':
    unittest.main()
