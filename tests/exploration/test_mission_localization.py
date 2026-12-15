"""Final-map priors and retries must not depend on an already stopped SLAM."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mapping/scripts'),str(ROOT/'src/edgeai_mission'),
              str(ROOT/'src/edgeai_navigation')]
from mission_localization import prepare_localization, start_localization_budget, save_localization_graph
from edgeai_runtime.mission_fleet import fleet_layout,localization_priors,configured_fleet


class MissionLocalization(unittest.TestCase):
    def test_compressed_remote_graph_is_restored_losslessly(self):
        import base64
        import zlib
        with tempfile.TemporaryDirectory() as temporary:
            data={'.posegraph': b'graph-data'*1000, '.data': b'scan-data'*1000}
            payload=dict(encoding='zlib+base64', **{ext:base64.b64encode(zlib.compress(value)).decode()
                         for ext,value in data.items()})
            node=NS(directory=Path(temporary),distributed_mapping=True,
                    create_client=Mock(),destroy_client=Mock(),event=Mock(),
                    service=Mock(return_value=NS(success=True,message=json.dumps(payload))))
            save_localization_graph(node)
            for ext,value in data.items():
                self.assertEqual((node.directory/('localization-graph'+ext)).read_bytes(),value)
            self.assertTrue((node.directory/'localization-graph.ready').exists())

    def test_delayed_authority_state_is_not_a_revocation(self):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        node=NS(sequences={'robot3':7},states={'robot3':dict(command_sequence=7,mode='MANUAL')},
                state_received={'robot3':0.},c={'authority_state_max_age_s':2.})
        LocalizationRuntime.check_owner(node)
        node.states['robot3']['command_sequence']=8
        with self.assertRaisesRegex(RuntimeError,'ownership changed'):
            LocalizationRuntime.check_owner(node)

    def test_startup_uses_native_manager_owner(self):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        from nav2_msgs.srv import ManageLifecycleNodes
        node=NS(localization_namespaces=['robot3'],localizer_name='slam_localization',
                event=Mock(),retry_localizer_start=Mock(),create_client=Mock())
        LocalizationRuntime.localization_transition(node,ManageLifecycleNodes.Request.STARTUP)
        self.assertEqual(node.retry_localizer_start.call_args_list[0].args,
                         ('/map_server','/shared_localization_manager/manage_nodes'))
        self.assertEqual(node.retry_localizer_start.call_args_list[1].args,
                         ('/robot3/slam_localization','/robot3/localization_manager/manage_nodes'))
        node.create_client.assert_not_called()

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
            starts=dict(robot1=[0.,0.,0.])
            if dual:starts['robot2']=[0.,-.6,0.]
            mission=dict(fleet=fleet_layout(dual,starts,list(starts) if joint else ['robot1']))
            prepare_localization(node,mission)
            self.assertEqual(node.start_localization.call_args.args, (dict(zip(node.localization_namespaces, [[1.,2.,0.]]+([[3.,4.,0.] if joint else [1.,1.4,0.]] if dual else []))),))
            # A retry after recovery uses local odometry displacement, not dead SLAM.
            node.odom['robot1']=odom(.1)
            node.map=None  # Previous map_server and SLAM no longer publish.
            node.tf_pose=Mock(side_effect=AssertionError('SLAM is stopped'))
            prepare_localization(node,mission)
            self.assertEqual(node.finalize_targets.call_count,1)
            self.assertAlmostEqual(node.start_localization.call_args.args[0][node.localization_namespaces[0]][0],1.1)
            self.assertTrue((d/'cooperative-targets.json').is_file())

    def test_joint_map_reuses_both_corrected_poses_on_retry(self):self.exercise()
    def test_single_mapper_uses_original_stationary_robot2_reference(self):self.exercise(joint=False)
    def test_single_robot_does_not_require_robot2_localization(self):self.exercise(joint=False,dual=False)

    def test_unmapped_robot_uses_fixed_initial_reference_and_its_own_odometry(self):
        fleet=fleet_layout(True,dict(robot1=[0.,0.,0.],robot2=[0.,-.6,0.]),['robot1'])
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
        from edgeai_mapping.localization_runtime import LocalizationRuntime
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
        from edgeai_mapping.localization_runtime import LocalizationRuntime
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
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        rclpy.init()
        try:
            with tempfile.TemporaryDirectory() as temporary:
                config=yaml.safe_load((ROOT/'src/edgeai_mapping/config/fleet_localization.yaml').read_text())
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
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary)
            for name in ('','robot2','robot3'):
                folder=d/name;folder.mkdir(exist_ok=True)
                (folder/'nav2-runtime.yaml').write_text('{}')
            n=NS(directory=d,c={},localization_namespaces=('robot1','robot2','robot3'),
                 joint_mapping=True,backend='slam',defer_localization_initialization=True,
                 acquire_manual=Mock())
            with patch('edgeai_mapping.localization_runtime.subprocess.Popen') as launch:
                LocalizationRuntime.start_localization(n,dict(robot1=[0,0,0],robot2=[1,0,0],robot3=[2,0,0]))
            n.log.close()
            self.assertIn('reused_navigation:=robot1,robot2,robot3',launch.call_args.args[0])
            n.acquire_manual.assert_not_called()

    def test_localization_initialization_does_not_acquire_motion_ownership(self):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        n=NS(initialized=False,backend='slam',localizer_name='slam_localization',localization_namespaces=('robot1','robot3'),
             localization_initial_poses=([0,0,0],[1,0,0]),
             create_client=Mock(),destroy_client=Mock(),wait_localizer_active=Mock(),
             acquire_manual=Mock())
        LocalizationRuntime.initialize_localization(n)
        self.assertTrue(n.initialized)
        self.assertEqual(n.wait_localizer_active.call_count,2)
        n.acquire_manual.assert_not_called()

    def test_navigation_ownership_is_acquired_separately_for_selected_robots(self):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        n=NS(c={'navigation_robots':['robot1','robot3']},localization_namespaces=('robot1','robot2','robot3'),
             sequences={'robot1':4},acquire_manual_many=Mock())
        LocalizationRuntime.acquire_localization_navigation(n)
        n.acquire_manual_many.assert_called_once_with(['robot3'])

    def test_authorities_are_requested_in_parallel_without_replaying(self):
        from concurrent.futures import Future
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        import time
        robots=['robot1','robot2','robot3','robot4']
        futures={r:Future() for r in robots}
        n=NS(c={'localization_startup_timeout_s':91.},sequences={},event=Mock(),
             states={r:dict(command_sequence=1,mode='STOPPED',phase='IDLE') for r in robots},
             state_received=dict.fromkeys(robots,time.monotonic()),manual={r:Mock() for r in robots})
        for r in robots:
            n.manual[r].service_is_ready.return_value=True
            n.manual[r].call_async.return_value=futures[r]
        def wait(predicate,timeout):
            self.assertEqual(timeout,91.)
            self.assertFalse(predicate())
            self.assertTrue(all(n.manual[r].call_async.call_count==1 for r in robots))
            for r in robots[:2]:
                futures[r].set_result(NS(success=True,message=json.dumps(dict(command_sequence=2))))
                n.states[r].update(command_sequence=2,mode='MANUAL')
            self.assertFalse(predicate())
            self.assertEqual(set(n.sequences),set(robots[:2]))
            for r in robots[2:]:
                futures[r].set_result(NS(success=True,message=json.dumps(dict(command_sequence=2))))
                n.states[r].update(command_sequence=2,mode='MANUAL')
            self.assertTrue(predicate())
        n.wait=wait
        LocalizationRuntime.acquire_manual_many(n,robots)
        self.assertEqual(set(n.sequences),set(robots))
        self.assertTrue(all(n.manual[r].call_async.call_count==1 for r in robots))

    def test_stage_retry_reattaches_to_live_localization_owner(self):
        from edgeai_tasks.stage_runtime import StageRuntime
        import threading
        runtime=StageRuntime.__new__(StageRuntime)
        runtime.config={'post_mapping_localization':True}
        runtime.lock=threading.Lock();runtime.state='IDLE';runtime.worker=None
        runtime.localizer=Mock();runtime.localizer.poll.return_value=None
        runtime.timeout=Mock(return_value=10.)
        runtime.operation_clock=Mock(return_value=lambda:0.)
        runtime.localization_state=Mock(return_value=dict(phase='STARTING',ready=False))
        runtime.check=Mock(side_effect=TimeoutError('caller deadline'))
        runtime.stop_process=Mock();runtime.stop_localization=Mock();runtime.launch=Mock()
        with self.assertRaisesRegex(TimeoutError,'caller deadline'):
            runtime.execute('start_localization',lambda:False)
        runtime.stop_localization.assert_not_called();runtime.launch.assert_not_called()
        runtime.localization_state.return_value=dict(phase='READY',ready=True)
        runtime.check.side_effect=None
        self.assertTrue(runtime.execute('start_localization',lambda:False)['ready'])
        runtime.stop_localization.assert_not_called();runtime.launch.assert_not_called()

    def test_shared_rescue_tree_reuses_prepared_localization(self):
        import xml.etree.ElementTree as ET
        tree=ET.parse(ROOT/'src/edgeai_mission/config/tasks/fleet_rescue.xml')
        operations=[n.attrib['operation'] for n in tree.iter('TaskUnit')]
        self.assertIn('acquire',operations)
        self.assertIn('dispatch_rescues',operations)
        self.assertNotIn('localize',operations)


if __name__=='__main__':unittest.main()


class SelectedLocalizationReadiness(unittest.TestCase):
    def node(self, failed=None):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        robots=('robot1','robot2','robot3','robot4')
        clock=[0.]
        pose=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))
        n=NS(c=dict(required_localization_namespaces=list(robots[:3]),localization_timeout_s=3.,
                    localization_stable_s=1.,navigation_robots=list(robots[:3])),
             localization_namespaces=robots,localization={r:NS(pose=NS(pose=pose)) for r in robots},
             now=lambda:clock[0],last_report=-1.,event=Mock(),publish_peer_poses=Mock(),
             localization_diagnostics=Mock(return_value={failed:dict(ready=False)}))
        def localized(robot):
            if robot=='robot4':raise AssertionError('Standby robot must not gate handover')
            return robot!=failed
        n.localized=Mock(side_effect=localized);n.laser_match=Mock(return_value=.95)
        n.wait=lambda *args:clock.__setitem__(0,clock[0]+.6)
        return n,LocalizationRuntime

    def test_standby_failure_does_not_block_selected_three_robots(self):
        n,runtime=self.node()
        runtime._localize(n)
        self.assertEqual({call.args[0] for call in n.localized.call_args_list},{'robot1','robot2','robot3'})
        self.assertEqual(n.event.call_args.kwargs['robots'],['robot1','robot2','robot3'])
        n.localization_diagnostics.assert_not_called()

    def test_selected_robot_failure_still_blocks_handover(self):
        n,runtime=self.node(failed='robot2')
        with self.assertRaisesRegex(RuntimeError,'did not converge'):runtime._localize(n)
        self.assertNotIn('robot4',{call.args[0] for call in n.localized.call_args_list})

    def test_localizer_startup_checks_only_selected_robots(self):
        n,runtime=self.node()
        n.localizer_name='slam_localization';n.retry_localizer_start=Mock()
        runtime.localization_transition(n,0)
        self.assertEqual([call.args[0] for call in n.retry_localizer_start.call_args_list],
                         ['/map_server','/robot1/slam_localization','/robot2/slam_localization','/robot3/slam_localization'])

    def test_unknown_empty_or_duplicate_selection_is_rejected(self):
        from edgeai_mapping.localization_runtime import readiness_namespaces
        n,_=self.node()
        for robots in ([],['robot5'],['robot1','robot1']):
            n.c['required_localization_namespaces']=robots
            with self.assertRaises(ValueError):readiness_namespaces(n)
