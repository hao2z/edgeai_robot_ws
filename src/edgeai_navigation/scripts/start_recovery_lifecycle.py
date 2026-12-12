"""Start a native Nav2 manager after local TF and services exist."""
import argparse
import time

import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from edgeai_nav.lifecycle_readiness import LifecycleStartup


def run(args):
    rclpy.init(args=args.ros_args)
    node=rclpy.create_node(args.manager.split('/')[0]+'_startup')
    buffer=Buffer();listener=TransformListener(buffer,node)
    startup=LifecycleStartup(node,args.manager,args.nodes,
        ready=lambda:buffer.can_transform(args.global_frame,args.robot_frame,Time()),
        poll_s=args.poll,query_timeout_s=args.query_timeout,retry_s=args.retry,
        event=lambda phase,**data:node.get_logger().info(phase+': '+str(data)))
    deadline=time.monotonic()+args.timeout
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if startup.tick():
                node.get_logger().info('LIFECYCLE_STARTUP_READY: '+args.manager)
                return 0
        node.get_logger().error('LIFECYCLE_STARTUP_TIMEOUT: manager='+args.manager+'; states='+str(startup.probe.states)+
                               '; command_pending='+str(startup.pending is not None))
        return 1
    finally:
        startup.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--manager',default='lifecycle_manager_recovery/manage_nodes')
    p.add_argument('--nodes',nargs='+',default=['recovery_costmap/recovery_costmap'])
    p.add_argument('--global-frame',required=True);p.add_argument('--robot-frame',required=True)
    p.add_argument('--poll',type=float,default=.25);p.add_argument('--retry',type=float,default=.25)
    p.add_argument('--query-timeout',type=float,default=1.);p.add_argument('--timeout',type=float,default=90.)
    args,ros=p.parse_known_args();args.ros_args=ros
    raise SystemExit(run(args))
