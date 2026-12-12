#!/usr/bin/env python3
"""Local mapping mask from R1 peer poses; never queries another robot's TF."""
from collections import deque
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException
from std_srvs.srv import SetBool
from edgeai_mapping.scan_mask import mask_scan
from edgeai_mapping.distributed_graph import compose, inverse


class PeerScanFilter(Node):
    def __init__(self,**node_options):
        super().__init__('mapping_peer_scan_filter',**node_options)
        for key,value in dict(robot='',robots=['robot1'],bounds=[-.3125,.1125,-.165,.165],
                margin_m=.05,max_age_s=.6,tf_wait_s=.3,queue_size=12,retry_interval_s=.02,
                prior_robots=[''],initial_pose_margin_m=.20,bootstrap_frame='',bootstrap_pose=[0.,0.,0.],tracking_frame='',initial_poses_json='{}').items():
            self.declare_parameter(key,value)
        self.robot=self.get_parameter('robot').value
        self.bounds=self.get_parameter('bounds').value
        self.margin=self.get_parameter('margin_m').value
        self.max_age=self.get_parameter('max_age_s').value
        self.prior_robots=set(self.get_parameter('prior_robots').value)
        self.prior_margin=float(self.get_parameter('initial_pose_margin_m').value)
        if not math.isfinite(self.prior_margin) or self.prior_margin<0:
            raise ValueError('initial_pose_margin_m must be finite and nonnegative')
        self.tf_wait=float(self.get_parameter('tf_wait_s').value)
        self.queue_size=int(self.get_parameter('queue_size').value)
        interval=float(self.get_parameter('retry_interval_s').value)
        if not all(math.isfinite(v) and v>0 for v in (self.tf_wait,interval)) or self.queue_size<1:
            raise ValueError('Invalid peer-filter queue settings')
        self.bootstrap_frame=self.get_parameter('bootstrap_frame').value
        self.bootstrap_pose=self.get_parameter('bootstrap_pose').value
        self.tracking_frame=self.get_parameter('tracking_frame').value
        self.tracking_correction=None
        self.tracking_aligned=False
        self.initial_poses=json.loads(self.get_parameter('initial_poses_json').value)
        self.pending=deque()
        self.last_warning=float('-inf')
        self.dropped=0
        self.peers={}
        self.enabled=True
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.output=self.create_publisher(LaserScan,'scan_slam',qos_profile_sensor_data)
        for robot in self.get_parameter('robots').value:
            if robot!=self.robot:
                self.create_subscription(PoseStamped,'/cooperative_rescue/peer_pose/'+robot,
                    lambda msg,r=robot:self.peers.update({r:msg}),1)
        self.create_subscription(LaserScan,'scan',self.scan,qos_profile_sensor_data)
        self.create_service(SetBool,'set_enabled',self.set_enabled)
        # Wall-clock retry remains bounded when the simulation clock is paused.
        self.create_timer(interval,self.flush,clock=rclpy.clock.Clock())

    def set_enabled(self,request,response):
        self.enabled=request.data
        if not self.enabled:self.pending.clear()
        response.success=True
        return response

    def scan(self,scan):
        if not self.enabled:return
        if len(self.pending)>=self.queue_size:
            self.pending.popleft();self.drop('queue full')
        self.pending.append((scan,time.monotonic()))
        self.flush()

    def drop(self,reason):
        self.dropped+=1
        now=time.monotonic()
        if now-self.last_warning>=10.:
            self.last_warning=now
            self.get_logger().warning('PEER_FILTER_SCAN_DROPPED: '+reason+
                                      '; total='+str(self.dropped)+'; raw scan not forwarded')

    def flush(self):
        while self.pending:
            scan,received=self.pending[0]
            if self.filtered(scan):
                self.pending.popleft()
            elif time.monotonic()-received>=self.tf_wait:
                self.pending.popleft();self.drop('exact-time TF unavailable')
            else:break

    def filtered(self,scan):
        if self.tracking_frame:
            return self.filtered_localization(scan)
        bootstrap=False
        try:
            tf=self.buffer.lookup_transform('map',scan.header.frame_id,Time.from_msg(scan.header.stamp)).transform
        except TransformException:
            # The first scan creates map/anchor alignment. Waiting for public map
            # here would deadlock startup; common odometry already has the priors.
            if not self.bootstrap_frame or not self.initial_poses:return False
            try:
                # Once public alignment exists, wait for its exact-time TF; do
                # not regress to initial priors on every small TF delivery lag.
                if self.buffer.can_transform('map',self.bootstrap_frame,Time()):return False
                tf=self.buffer.lookup_transform(self.bootstrap_frame,scan.header.frame_id,
                                                Time.from_msg(scan.header.stamp)).transform
                bootstrap=True
            except TransformException:return False
        q=tf.rotation
        laser=[tf.translation.x,tf.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        if bootstrap:laser=compose(self.bootstrap_pose,laser)
        output=scan
        stamp=Time.from_msg(scan.header.stamp).nanoseconds
        if bootstrap:
            for robot,pose in self.initial_poses.items():
                if robot!=self.robot:
                    output,_=mask_scan(output,compose(inverse(pose),laser),self.bounds,
                        max(self.margin,self.prior_margin) if robot in self.prior_robots else self.margin)
            self.output.publish(output)
            return True
        for robot,peer in self.peers.items():
            age=(stamp-Time.from_msg(peer.header.stamp).nanoseconds)/1e9
            if peer.header.frame_id!='map' or not -self.max_age<=age<=self.max_age:continue
            q=peer.pose.orientation;p=peer.pose.position
            pose=[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
            # mask_scan takes peer_from_laser, not laser_from_peer.
            output,_=mask_scan(output,compose(inverse(pose),laser),self.bounds,
                        max(self.margin,self.prior_margin) if robot in self.prior_robots else self.margin)
        self.output.publish(output)
        return True

    @staticmethod
    def planar(tf):
        q=tf.rotation
        return [tf.translation.x,tf.translation.y,
                math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]

    def filtered_localization(self,scan):
        # Odometry is sampled at the scan time. The map correction is the latest
        # localizer output: requiring that output at this input scan's time
        # creates a feedback deadlock, both at startup and after TF lag.
        stamp=Time.from_msg(scan.header.stamp)
        try:
            motion=self.planar(self.buffer.lookup_transform(self.tracking_frame,scan.header.frame_id,stamp).transform)
            try:
                correction=self.buffer.lookup_transform('map',self.tracking_frame,Time()).transform
                self.tracking_correction=self.planar(correction);self.tracking_aligned=True
            except TransformException:
                if self.tracking_correction is None:
                    base=self.planar(self.buffer.lookup_transform(self.bootstrap_frame,scan.header.frame_id,stamp).transform)
                    self.tracking_correction=compose(compose(self.bootstrap_pose,base),inverse(motion))
            laser=compose(self.tracking_correction,motion)
        except TransformException:return False
        poses={}
        if not self.tracking_aligned:poses.update(self.initial_poses)
        for robot,peer in self.peers.items():
            age=(stamp.nanoseconds-Time.from_msg(peer.header.stamp).nanoseconds)/1e9
            if peer.header.frame_id=='map' and -self.max_age<=age<=self.max_age:
                q=peer.pose.orientation;p=peer.pose.position
                poses[robot]=[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        output=scan
        for robot,pose in poses.items():
            if robot!=self.robot:output,_=mask_scan(output,compose(inverse(pose),laser),self.bounds,
                        max(self.margin,self.prior_margin) if robot in self.prior_robots else self.margin)
        self.output.publish(output)
        return True


def main():
    rclpy.init();node=PeerScanFilter()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
