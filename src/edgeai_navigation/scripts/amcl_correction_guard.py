"""Forward AMCL corrections to public TF only if consistent with recent accepted TF."""
from collections import deque
from math import cos, hypot, isfinite, pi, remainder, sin

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


class CorrectionWindow:
    def __init__(self, window, shift, yaw, startup):
        self.window, self.shift, self.yaw, self.startup = window, shift, yaw, startup
        self.reset()

    def reset(self):
        self.history = deque()
        self.first_stamp = None

    def accept(self, stamp, pose, base):
        if not all(isfinite(x) for x in (stamp, *pose, *base)):
            return False
        if self.history and stamp <= self.history[-1][0]:
            return False
        if self.first_stamp is None:
            self.first_stamp = stamp
        # Keep at least the last accepted correction even when no newer one passes.
        while len(self.history) > 1 and self.history[1][0] <= stamp-self.window:
            self.history.popleft()
        if stamp-self.first_stamp >= self.startup:
            x, y, yaw = pose
            bx, by = base
            for _, (old_x, old_y, old_yaw) in self.history:
                angle = abs(remainder(yaw-old_yaw, 2*pi))
                dx = x-old_x + (cos(yaw)-cos(old_yaw))*bx - (sin(yaw)-sin(old_yaw))*by
                dy = y-old_y + (sin(yaw)-sin(old_yaw))*bx + (cos(yaw)-cos(old_yaw))*by
                if angle>self.yaw or hypot(dx,dy)>self.shift:
                    return False
        self.history.append((stamp,pose))
        return True


class CorrectionGuard(Node):
    def __init__(self):
        super().__init__('amcl_correction_guard')
        names = self.declare_parameter('robots', ['robot1']).value
        odom = self.declare_parameter('odom_frames', ['robot1/odom']).value
        base = self.declare_parameter('base_frames', ['robot1/base_footprint']).value
        settings = [float(self.declare_parameter(k,v).value) for k,v in
                    [('window_s',3.),('max_shift_m',.25),('max_yaw_rad',.25),('startup_grace_s',5.)]]
        if not all(isfinite(x) and x>0 for x in settings):
            raise ValueError('AMCL correction guard limits must be finite and positive')
        self.output = self.create_publisher(TFMessage,'/tf',100)
        self.links = {}
        for name, of, bf in zip(names,odom,base,strict=True):
            prefix='/'+name+'/'
            topic=prefix+'amcl_tf'
            pub=self.create_publisher(TFMessage,topic,100)
            window=CorrectionWindow(*settings)
            self.links[of]=dict(pub=pub,base_frame=bf,position=(0.,0.),window=window,rejected=False)
            self.create_subscription(TFMessage,topic,lambda m,f=of:self.corrections(f,m),100)
            self.create_subscription(PoseWithCovarianceStamped,prefix+'initialpose',
                lambda m,w=window:w.reset() if m.header.frame_id=='map' else None,qos_profile_sensor_data)
        self.create_subscription(TFMessage,'/tf',self.odom_transforms,100)

    def odom_transforms(self,msg):
        for t in msg.transforms:
            link=self.links.get(t.header.frame_id)
            if link:
                if t.child_frame_id==link['base_frame']:
                    p=t.transform.translation
                    link['position']=(p.x,p.y)
                link['pub'].publish(TFMessage(transforms=[t]))

    def corrections(self,frame,msg):
        from math import atan2
        link=self.links[frame]
        for t in msg.transforms:
            if t.child_frame_id!=frame or t.header.frame_id!='map':
                continue
            p,q=t.transform.translation,t.transform.rotation
            yaw=atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            stamp=t.header.stamp.sec+t.header.stamp.nanosec*1.e-9
            if link['window'].accept(stamp,(p.x,p.y,yaw),link['position']):
                self.output.publish(TFMessage(transforms=[t]))
                if link['rejected']:
                    self.get_logger().info(f'AMCL_CORRECTION_ACCEPTED: {frame}')
                link['rejected']=False
            elif not link['rejected']:
                self.get_logger().warning(f'AMCL_CORRECTION_REJECTED: map -> {frame} at {stamp:.2f} s')
                link['rejected']=True


if __name__=='__main__':
    rclpy.init()
    node=CorrectionGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
