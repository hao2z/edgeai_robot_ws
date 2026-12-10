"""Final-map priors and retries must not depend on an already stopped SLAM."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission/scripts'),str(ROOT/'src/edgeai_mission'),
              str(ROOT/'src/edgeai_navigation')]
from mission_localization import prepare_localization, start_localization_budget
from edgeai_tasks.mission_fleet import fleet_layout,localization_priors,configured_fleet


class MissionLocalization(unittest.TestCase):
    def test_startup_budget_waits_for_first_clock_at_late_mission_time(self):
        current=[0.]
        node=NS(now=lambda:current[0],deadline=240.)
        def wait(predicate,timeout):
            self.assertEqual(node.deadline,float('inf'))
            self.assertEqual(timeout,240.)
            self.assertFalse(predicate())
            current[0]=285.
            self.assertTrue(predicate())
        node.wait=wait
        start_localization_budget(node,240.)
        self.assertEqual(node.deadline,525.)

    def test_missing_clock_does_not_arm_a_false_ros_deadline(self):
        node=NS(now=lambda:0.,wait=Mock(side_effect=RuntimeError('clock wait timeout')))
        with self.assertRaisesRegex(RuntimeError,'clock wait timeout'):
            start_localization_budget(node,37.)
        self.assertEqual(node.deadline,float('inf'))
        self.assertEqual(node.wait.call_args.args[1],37.)

    def test_runtime_requires_explicit_fleet_schema(self):
        with self.assertRaises(KeyError):configured_fleet(dict(joint_mapping=True,cooperative=True))

    def exercise(self,joint=True,dual=True):
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary)
            (d/'cooperative-map.yaml').write_text('image: map.pgm\n')
            (d/'targets.json').write_text(json.dumps(dict(map_binding=dict(finalized=True))))
            (d/'mission-reference.json').write_text(json.dumps(dict(mapping_start_pose=[1.,2.,0.],initial_odoms={'robot2':[0.,0.,0.]})))
            def odom(x):return NS(pose=NS(pose=NS(position=NS(x=x,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
            node=NS(directory=d,joint_mapping=joint,c=dict(initial_relative_pose=[0.,-.6,0.]),
                localization_namespaces=('robot1','robot2') if dual else ('robot1',),map=object(),now=lambda:1.,
                odom={'robot1':odom(0.),'robot2':odom(0.)},finalize_targets=Mock(),stop_slam=Mock(),
                start_localization=Mock(),event=Mock())
            node.wait=lambda p,t:self.assertTrue(p())
            node.tf_pose=lambda frame:[1.,2.,0.] if frame=='robot1/base_footprint' else [3.,4.,0.]
            prepare_localization(node,dict(fleet=fleet_layout(dual,(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (dual) else dict(robot1=[0.,0.,0.])),(list(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (dual) else dict(robot1=[0.,0.,0.]))[:2 if joint else 1]))))
            self.assertEqual(node.start_localization.call_args.args,([1.,2.,0.],[3.,4.,0.] if joint else [1.,1.4,0.] if dual else None))
            # A retry after recovery uses local odometry displacement, not dead SLAM.
            node.odom['robot1']=odom(.1)
            node.map=None  # Previous map_server and SLAM no longer publish.
            node.tf_pose=Mock(side_effect=AssertionError('SLAM is stopped'))
            prepare_localization(node,dict(fleet=fleet_layout(dual,(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (dual) else dict(robot1=[0.,0.,0.])),(list(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (dual) else dict(robot1=[0.,0.,0.]))[:2 if joint else 1]))))
            self.assertEqual(node.finalize_targets.call_count,1)
            self.assertAlmostEqual(node.start_localization.call_args.args[0][0],1.1)
            self.assertTrue((d/'cooperative-targets.json').is_file())

    def test_joint_map_reuses_both_corrected_poses_on_retry(self):self.exercise()
    def test_single_mapper_uses_original_stationary_robot2_reference(self):self.exercise(joint=False)
    def test_single_robot_does_not_require_robot2_localization(self):self.exercise(joint=False,dual=False)

    def test_unmapped_robot_uses_fixed_initial_reference_and_its_own_odometry(self):
        fleet=fleet_layout(True,(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (False) or (True) else dict(robot1=[0.,0.,0.])),(list(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (False) or (True) else dict(robot1=[0.,0.,0.]))[:2 if False else 1]))
        reference=dict(mapping_start_pose=[1.,2.,0.],initial_odoms={'robot2':[0.,0.,0.]})
        priors=localization_priors(fleet,{'robot1':[9.,9.,1.]},{'robot2':[.2,0.,0.]},reference)
        self.assertEqual(priors['robot1'],[9.,9.,1.])
        self.assertEqual(priors['robot2'],[1.2,1.4,0.])
        with self.assertRaisesRegex(ValueError,'reference missing'):
            localization_priors(fleet,{'robot1':[9.,9.,1.]},{'robot2':[.2,0.,0.]})


class LocalizationTracking(unittest.TestCase):
    def test_forced_updates_only_during_stationary_convergence_and_one_pending(self):
        from concurrent.futures import Future
        from rclpy.time import Time
        from edgeai_tasks.localization_runtime import LocalizationRuntime
        velocity=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.))
        odom=NS(header=NS(stamp=Time(seconds=10.).to_msg()),twist=NS(twist=velocity))
        client=Mock();pending=Future();client.call_async.return_value=pending
        n=NS(localizing=False,closing=False,nomotion={'robot1':client},nomotion_pending={},
             odom={'robot1':odom},now=lambda:10.,c={'max_data_age_s':.5})
        LocalizationRuntime.update_at_rest(n);client.call_async.assert_not_called()
        n.localizing=True
        LocalizationRuntime.update_at_rest(n)
        LocalizationRuntime.update_at_rest(n)
        self.assertEqual(client.call_async.call_count,1)
        pending.set_result(NS())
        velocity.linear.x=.1
        LocalizationRuntime.update_at_rest(n)
        self.assertEqual(client.call_async.call_count,1)
        velocity.linear.x=0.;n.now=lambda:11.
        LocalizationRuntime.update_at_rest(n)
        self.assertEqual(client.call_async.call_count,1)
        n.now=lambda:10.
        LocalizationRuntime.update_at_rest(n)
        self.assertEqual(client.call_async.call_count,2)

    def test_tracking_checks_live_tf_and_scan_without_forcing_amcl_pose_publication(self):
        from rclpy.time import Time
        from edgeai_tasks.localization_runtime import LocalizationRuntime
        cov=[0.]*36
        n=NS(localization={'robot1':NS(header=NS(stamp=Time(seconds=1.).to_msg()),
                                      pose=NS(covariance=cov))},localizing=False,
             backend='amcl',now=lambda:10.,c={'max_data_age_s':.5,'max_std_xy_m':.15,
                              'max_std_yaw_rad':.2,'min_scan_match_ratio':.55},
             covariance_ok=lambda s:LocalizationRuntime.covariance_ok(n,s),
             buffer=Mock(),laser_match=Mock(return_value=.9))
        n.buffer.lookup_transform.return_value=NS(header=NS(stamp=Time(seconds=9.9).to_msg()))
        self.assertTrue(LocalizationRuntime.localized(n,'robot1'))
        n.localizing=True
        self.assertFalse(LocalizationRuntime.localized(n,'robot1'))
        n.localizing=False;n.laser_match.return_value=.1
        self.assertFalse(LocalizationRuntime.localized(n,'robot1'))
        n.laser_match.return_value=.9
        n.buffer.lookup_transform.return_value=NS(header=NS(stamp=Time(seconds=9.).to_msg()))
        # A fresh scan/TF pair is authoritative even when the independently
        # requested latest transform carries a different timestamp.
        self.assertTrue(LocalizationRuntime.localized(n,'robot1'))
        n.buffer.lookup_transform.return_value=NS(header=NS(stamp=Time(seconds=10.01).to_msg()))
        self.assertTrue(LocalizationRuntime.localized(n,'robot1',require_data=True))
        n.buffer.lookup_transform.assert_not_called()
        n.laser_match.side_effect=ValueError('fresh scan/TF pair unavailable')
        with self.assertRaisesRegex(ValueError,'fresh scan/TF pair unavailable'):
            LocalizationRuntime.localized(n,'robot1',require_data=True)
        n.laser_match.side_effect=None
        n.buffer.lookup_transform.return_value=NS(header=NS(stamp=Time(seconds=9.9).to_msg()))
        cov[0]=1.
        with self.assertRaisesRegex(ValueError,'covariance'):
            LocalizationRuntime.localized(n,'robot1',require_data=True)

    def test_ready_owner_releases_initialization_subscriptions_and_action_clients(self):
        import rclpy
        import yaml
        from edgeai_tasks.localization_runtime import LocalizationRuntime
        rclpy.init()
        try:
            with tempfile.TemporaryDirectory() as temporary:
                config=yaml.safe_load((ROOT/'src/edgeai_mission/config/fleet_localization.yaml').read_text())
                config['localization_namespaces']=['robot1','robot2']
                n=LocalizationRuntime(temporary,config)
                try:
                    self.assertEqual(len(n.initialization_subscriptions),7)
                    n.finish_initialization()
                    n.finish_initialization()  # Repeated READY handling is harmless.
                    self.assertFalse(n.initialization_subscriptions)
                    self.assertIsNone(n.nomotion_timer)
                    self.assertFalse(n.nav);self.assertFalse(n.nomotion)
                    topics={sub.topic_name for sub in n.subscriptions}
                    self.assertNotIn('/robot1/scan',topics)
                    self.assertNotIn('/map',topics)
                    self.assertIn('/robot1/localization_pose',topics)
                    self.assertIn('/tf',topics)
                finally:n.destroy_node()
        finally:rclpy.shutdown()

    def test_joint_localization_reuses_all_three_navigation_stacks(self):
        from unittest.mock import patch
        from edgeai_tasks.localization_runtime import LocalizationRuntime
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary)
            for name in ('','robot2','robot3'):
                folder=d/name;folder.mkdir(exist_ok=True)
                (folder/'nav2-runtime.yaml').write_text('{}')
            n=NS(directory=d,c={},localization_namespaces=('robot1','robot2','robot3'),
                 joint_mapping=True,backend='slam',defer_localization_initialization=True,
                 acquire_manual=Mock())
            with patch('edgeai_tasks.localization_runtime.subprocess.Popen') as launch:
                LocalizationRuntime.start_localization(n,[0,0,0],[1,0,0],[2,0,0])
            n.log.close()
            self.assertIn('reused_navigation:=robot1,robot2,robot3',launch.call_args.args[0])
            self.assertEqual(n.acquire_manual.call_count,3)

    def test_shared_rescue_tree_reuses_prepared_localization(self):
        import xml.etree.ElementTree as ET
        tree=ET.parse(ROOT/'src/edgeai_mission/config/tasks/fleet_rescue.xml')
        operations=[n.attrib['operation'] for n in tree.iter('TaskUnit')]
        self.assertIn('acquire',operations)
        self.assertIn('dispatch_rescues',operations)
        self.assertNotIn('localize',operations)


if __name__=='__main__':unittest.main()
