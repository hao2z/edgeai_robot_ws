"""Local-only TF and R1 peer pose contract for mapping/localization masks."""
import importlib.util
import json
import math
from pathlib import Path
import unittest
from unittest.mock import Mock
from unittest.mock import patch


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'Requires ROS environment')
class PeerMask(unittest.TestCase):
    def exercise_delayed_tf(self, *, bootstrap=False, expire=False, offset=0., prior=False):
        import rclpy
        from geometry_msgs.msg import TransformStamped, PoseStamped
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import LaserScan
        from tf2_ros import TransformException
        root=Path(__file__).resolve().parents[2]
        spec=importlib.util.spec_from_file_location('peer_filter',root/'src/edgeai_mapping/scripts/peer_scan_filter.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parameters=[Parameter('robot',value='scout'),Parameter('robots',value=['scout','helper'])]
        if prior:
            parameters += [Parameter('prior_robots',value=['helper']),Parameter('initial_pose_margin_m',value=.20)]
        if bootstrap:
            parameters += [Parameter('bootstrap_frame',value='scout/global_odom'),
                           Parameter('bootstrap_pose',value=[float(offset),0.,0.]),
                           Parameter('initial_poses_json',value=json.dumps(
                               {'scout':[offset,0,0],'helper':[offset+1.,0,0]}))]
        rclpy.init(args=[])
        node=module.PeerScanFilter(parameter_overrides=parameters)
        try:
            node.output=Mock();node.buffer=Mock()
            node.buffer.lookup_transform.side_effect=TransformException('TF arrives later')
            node.buffer.can_transform.return_value=False
            scan=LaserScan();scan.header.frame_id='scout/lidar';scan.header.stamp.sec=10
            scan.range_min=.05;scan.range_max=5.;scan.angle_increment=.1;scan.ranges=[1.,2.]
            peer=PoseStamped();peer.header.frame_id='map';peer.header.stamp.sec=10
            peer.pose.position.x=1.;peer.pose.position.y=-.30 if prior else 0.
            peer.pose.orientation.w=1.;node.peers['helper']=peer
            tf=TransformStamped();tf.transform.rotation.w=1.
            with patch.object(module.time,'monotonic',return_value=1.):
                node.scan(scan)
            node.output.publish.assert_not_called()
            self.assertEqual(len(node.pending),1)
            if expire:
                with patch.object(module.time,'monotonic',return_value=2.):node.flush()
                node.output.publish.assert_not_called();self.assertFalse(node.pending)
            else:
                if bootstrap:
                    node.buffer.lookup_transform.side_effect=lambda target,*_: (
                        tf if target=='scout/global_odom' else (_ for _ in ()).throw(TransformException('No public map yet')))
                else:node.buffer.lookup_transform.side_effect=None;node.buffer.lookup_transform.return_value=tf
                with patch.object(module.time,'monotonic',return_value=1.1):node.flush()
                self.assertFalse(node.pending)
                masked=node.output.publish.call_args.args[0]
                self.assertTrue(math.isnan(masked.ranges[0]));self.assertEqual(masked.ranges[1],2.)
                self.assertEqual(masked.header.stamp,scan.header.stamp)
        finally:node.destroy_node();rclpy.shutdown()

    def test_delayed_tf_is_filtered_before_publication(self):
        self.exercise_delayed_tf()

    def test_parked_coarse_prior_covers_return_outside_tracking_margin(self):
        self.exercise_delayed_tf(prior=True)

    def test_expired_tf_never_forwards_raw_scan(self):
        self.exercise_delayed_tf(expire=True)

    def test_first_scan_uses_initial_reference_without_waiting_for_map(self):
        self.exercise_delayed_tf(bootstrap=True)

    def test_localization_first_scan_uses_nonzero_map_seed(self):
        self.exercise_delayed_tf(bootstrap=True,offset=2.)

    def test_localization_does_not_wait_for_its_own_current_scan_tf(self):
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import LaserScan
        from tf2_ros import TransformException
        root=Path(__file__).resolve().parents[2]
        spec=importlib.util.spec_from_file_location('peer_filter',root/'src/edgeai_mapping/scripts/peer_scan_filter.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        rclpy.init()
        node=module.PeerScanFilter(parameter_overrides=[Parameter('robot',value='scout'),
            Parameter('tracking_frame',value='scout/odom'),Parameter('bootstrap_frame',value='scout/base'),
            Parameter('bootstrap_pose',value=[2.,0.,0.]),
            Parameter('initial_poses_json',value='{"scout":[2,0,0],"helper":[3,0,0]}')])
        try:
            node.output=Mock();node.buffer=Mock()
            correction_available=[False]
            def transform(target,source,stamp):
                tf=TransformStamped();tf.transform.rotation.w=1.
                if target=='map':
                    self.assertEqual(source,'scout/odom');self.assertEqual(stamp.nanoseconds,0)
                    if not correction_available[0]:raise TransformException('No localizer output yet')
                    tf.transform.translation.x=-8.
                elif target=='scout/odom':
                    self.assertEqual(stamp.nanoseconds,10_000_000_000)
                    tf.transform.translation.x=10.
                return tf
            node.buffer.lookup_transform.side_effect=transform
            scan=LaserScan();scan.header.frame_id='scout/laser';scan.header.stamp.sec=10
            scan.range_min=.05;scan.range_max=5.;scan.angle_increment=.1;scan.ranges=[1.,2.]
            node.scan(scan)
            self.assertTrue(math.isnan(node.output.publish.call_args.args[0].ranges[0]))
            self.assertFalse(node.tracking_aligned)
            correction_available[0]=True;node.scan(scan)
            self.assertTrue(node.tracking_aligned);self.assertEqual(node.output.publish.call_count,2)
            correction_available[0]=False;node.scan(scan)
            self.assertTrue(node.tracking_aligned);self.assertEqual(node.output.publish.call_count,3)
            self.assertFalse(node.pending)
        finally:node.destroy_node();rclpy.shutdown()

    def test_mask_without_peer_tf_and_preserve_missing_or_stale_data(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import LaserScan
        from std_srvs.srv import SetBool

        root=Path(__file__).resolve().parents[2]
        spec=importlib.util.spec_from_file_location('peer_filter',
            root/'src/edgeai_mapping/scripts/peer_scan_filter.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        rclpy.init(args=[])
        # Arbitrary names: no robot1/robot2 dependency or peer TF available.
        try:
            node=module.PeerScanFilter(parameter_overrides=[Parameter('robot',value='scout'),
                Parameter('robots',value=['scout','helper','third'])])
            try:
                node.output=Mock()
                tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='scout/lidar'
                tf.transform.rotation.w=1.
                node.buffer.set_transform_static(tf,'test')
                scan=LaserScan();scan.header.frame_id='scout/lidar';scan.header.stamp.sec=10
                scan.angle_increment=.1;scan.range_min=.05;scan.range_max=5.;scan.ranges=[1.,2.]
                peer=PoseStamped();peer.header.frame_id='map';peer.header.stamp.sec=10
                peer.pose.position.x=1.;peer.pose.orientation.w=1.
                node.peers={'helper':peer}
                node.scan(scan)
                masked=node.output.publish.call_args.args[0]
                self.assertTrue(math.isnan(masked.ranges[0]))
                self.assertEqual(masked.ranges[1],2.)
                self.assertEqual(scan.ranges[0],1.)
                peer.header.stamp.sec=8
                node.scan(scan)
                self.assertIs(node.output.publish.call_args.args[0],scan)
                node.peers.clear();node.scan(scan)
                self.assertIs(node.output.publish.call_args.args[0],scan)
                node.output.reset_mock()
                node.set_enabled(SetBool.Request(data=False),SetBool.Response())
                node.scan(scan);node.output.publish.assert_not_called()
            finally:node.destroy_node()
        finally:rclpy.shutdown()


if __name__=='__main__':unittest.main()
