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
    def test_controller_failure_reaches_outer_recovery_without_local_clear(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        with tempfile.TemporaryDirectory() as tmp:
            for policy,path in managed_trees(source,tmp,namespace='/robot3').items():
                with self.subTest(policy=policy):
                    tree=ET.parse(path)
                    recovery=tree.find('.//RecoveryNode[@name="NavigateRecovery"]')
                    follow=recovery.find('./PipelineSequence/PublishActivePath/FollowPath')
                    self.assertIsNotNone(follow)
                    self.assertEqual(follow.get('error_code_id'),'{follow_path_error_code}')
                    self.assertIsNotNone(recovery.find('./Fallback[@name="RecoveryFallback"]'))
                    self.assertFalse(any(node.get('service_name')=='local_costmap/clear_entirely_local_costmap'
                                         for node in tree.iter('ClearEntireCostmap')))

    def test_recovery_action_overrides_reach_every_policy_and_yield_branch(self):
        config_dir=ROOT/'src/edgeai_navigation/config'
        actions=yaml.safe_load((config_dir/'recovery_actions.yaml').read_text())
        # Change every value so XML defaults cannot accidentally satisfy the test.
        actions.update(distances=[.04,.08], angles=[.15,.3],
                       occupied_distances=[.03,.12], occupied_angles=[.12,.4],
                       max_distance=.25, max_angle=.7, unchecked_distance=.09,
                       unchecked_angle=.32, ordinary_linear_speed=.07,
                       ordinary_translation_time_allowance=5., occupied_linear_speed=.025,
                       unchecked_linear_speed=.02, translation_time_allowance=12.,
                       rotation_time_allowance=8., no_progress_timeout_s=2.3,
                       no_progress_distance_m=.007, retry_progress_m=.04)
        with tempfile.TemporaryDirectory() as tmp:
            source=Path(tmp)/'behavior_trees/tree.xml'
            source.parent.mkdir()
            source.write_text((config_dir/'behavior_trees/navigate_with_recovery.xml').read_text())
            settings=Path(tmp)/'recovery_actions.yaml'
            settings.write_text(yaml.safe_dump(actions))
            for policy,path in managed_trees(source,tmp).items():
                with self.subTest(policy=policy):
                    tree=ET.parse(path)
                    selectors=list(tree.iter('SelectRecovery'))
                    self.assertGreaterEqual(len(selectors),2)
                    for selector in selectors:
                        for key in ('distances','angles','occupied_distances','occupied_angles'):
                            self.assertEqual(selector.get(key),';'.join(map(str,actions[key])))
                        for key in ('max_distance','max_angle','retry_progress_m','retry_progress_rad',
                                    'reverse_penalty','continuation_bonus','max_same_direction',
                                    'unchecked_distance','unchecked_angle'):
                            self.assertEqual(float(selector.get(key)),actions[key])
                    guards=list(tree.iter('RecoveryMotionProgress'))
                    self.assertGreaterEqual(len(guards),3)
                    for guard in guards:
                        self.assertEqual(float(guard.get('timeout_s')),2.3)
                        self.assertEqual(float(guard.get('distance_m')),.007)
                        self.assertEqual(guard.get('odom_frame'),'odom')
                        self.assertEqual(len(guard),1)
                        self.assertIn(guard[0].tag,('BackUp','FreshDriveOnHeading'))
                        self.assertNotIn(guard[0].get('server_name'),
                                         ('escape_occupied','escape_occupied_unchecked'))
                    for node in tree.iter():
                        if node.tag == 'Spin':
                            self.assertEqual(float(node.get('time_allowance')),8.)
                            self.assertEqual(node.get('spin_dist'),'{recovery_angle}')
                        elif node.tag in ('BackUp','FreshDriveOnHeading'):
                            server=node.get('server_name','')
                            unchecked=server == 'escape_occupied_unchecked'
                            occupied=server == 'escape_occupied'
                            self.assertEqual(float(node.get('backup_speed' if node.tag == 'BackUp' else 'speed')),
                                             .02 if unchecked else .025 if occupied else .07)
                            self.assertEqual(float(node.get('time_allowance')),12. if unchecked or occupied else 5.)
                            distance=node.get('backup_dist' if node.tag == 'BackUp' else 'dist_to_travel')
                            self.assertEqual(distance,'{recovery_distance}')
            # Typos, missing keys, bad shapes and unsafe bounds must fail at generation.
            for key,value in (('typo',1),('distances',.1),('max_angle',[.7]),
                              ('ordinary_linear_speed',False),('unchecked_angle',float('nan')),
                              ('occupied_distances',[]),('unchecked_distance',.3)):
                with self.subTest(invalid=key):
                    settings.write_text(yaml.safe_dump(dict(actions,**{key:value})))
                    with self.assertRaises(ValueError):managed_trees(source,tmp)
            del actions['occupied_linear_speed']
            settings.write_text(yaml.safe_dump(actions))
            with self.assertRaises(ValueError):managed_trees(source,tmp)

    def test_recovery_tf_timing_shared_with_all_policy_selectors(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        with tempfile.TemporaryDirectory() as tmp:
            timing={'recovery_tf_max_age_s':.9,'recovery_tf_future_tolerance_s':.2,
                    'recovery_tf_wait_timeout_s':3.}
            config={'local_costmap':{'local_costmap':{'ros__parameters':{}}},
                    'behavior_server':{'ros__parameters':timing}}
            runtime=Path(tmp)/'nav2-runtime.yaml'
            runtime.write_text(yaml.safe_dump(config))
            for path in managed_trees(source,tmp).values():
                for selector in ET.parse(path).iter('SelectRecovery'):
                    self.assertEqual(selector.get('tf_max_age'),'0.9')
                    self.assertEqual(selector.get('tf_future_tolerance'),'0.2')
                    self.assertEqual(selector.get('tf_wait_timeout'),'3.0')
            timing['recovery_tf_max_age_s']=-1
            runtime.write_text(yaml.safe_dump(config))
            with self.assertRaises(ValueError):managed_trees(source,tmp)

    def test_frontier_heading_is_a_planning_input_not_an_arrival_requirement(self):
        self.assertEqual(POLICIES['frontier'],('frontier_goal_checker','GridBasedFrontier'))
        self.assertEqual(CONTROLLERS['frontier'],'FollowPathFrontier')

    def test_fixed_plugins_preserve_recovery_tree(self):
        source=ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml'
        source_retry=ET.parse(source).find('.//RetryRecovery').get('num_attempts')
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
                retry=tree.find('.//RetryRecovery')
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
                motion = recovery.find("./Fallback/Sequence/Fallback[@name='CheckedOrUncheckedRecovery']")
                self.assertEqual([branch.get('name') for branch in motion],
                                 ['CheckedRecovery', 'UncheckedRecovery'])
                checked, unchecked = motion
                self.assertEqual(unchecked.tag,'RetryRecovery')
                self.assertEqual(unchecked.get('max_total_attempts'),'8')
                selectors=unchecked.findall('./Sequence/Fallback/SelectRecovery')
                self.assertEqual(len(selectors),2)
                self.assertEqual(selectors[1].get('unchecked'),'true')
                self.assertEqual([a.get('spin_dist') for a in unchecked.iter('Spin')], ['{recovery_angle}'])
                self.assertTrue(all(a.get('server_name') == 'spin_occupied_unchecked' for a in unchecked.iter('Spin')))
                self.assertIsNotNone(unchecked.find('./Sequence/SubTree[@ID="RecoveryStartCheck"]'))
                self.assertIsNotNone(checked.find('.//RetryRecovery/Sequence/SubTree[@ID="RecoveryStartCheck"]'))
                probe = tree.find('./BehaviorTree[@ID="RecoveryStartCheck"]/Fallback')
                self.assertEqual(probe.find('ComputePathToPose').get('planner_id'), planner)
                self.assertEqual(probe.find('ComputePathToPose').get('path'), '{recovery_probe_path}')
                self.assertIsNotNone(probe.find('Inverter/PlannerStartOccupied'))
                self.assertTrue(all(action.get('server_name') == 'escape_occupied_unchecked' for action in unchecked.iter('FreshDriveOnHeading')))
                self.assertTrue(all(action.get('server_name') != 'escape_occupied_unchecked'
                                    for action in checked.iter('FreshDriveOnHeading')))
                checked_guards = {condition.get('code') for condition in
                                  checked.findall('./Fallback[@name="CheckedRecoveryEligible"]//ScriptCondition')}
                self.assertEqual('compute_path_error_code == 207 || compute_path_error_code == 208' in checked_guards,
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
                self.assertEqual(tree.find('.//OptionalPeerAction[@name="CheckPeerBlockage"]').get('server_name'),
                                 '/navigation/check_peer_blockage')
                self.assertEqual(tree.find('.//OptionalPeerAction[@name="YieldIdlePeer"]').get('server_name'),
                                 '/navigation/yield_checked_peer')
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
                tree = ET.parse(path)
                self.assertEqual(tree.find('.//OptionalPeerAction[@name="CheckPeerBlockage"]').get('server_name'),
                                 '/robot2/navigation/check_peer_blockage')
                self.assertEqual(tree.find('.//OptionalPeerAction[@name="YieldIdlePeer"]').get('server_name'),
                                 '/robot2/navigation/yield_checked_peer')



if __name__=='__main__':
    unittest.main()
