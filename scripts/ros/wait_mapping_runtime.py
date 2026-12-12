"""Mapping readiness barrier with bounded recovery of failed lifecycle startup."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


def main(directory,timeout=105.):
    config=json.loads((directory/'mission-runtime.json').read_text())
    robots=config['fleet']['mapping_robots']
    from edgeai_runtime.mission_fleet import slam_robots
    slammers=slam_robots(config)
    interval=float(config.get('stage_management',{}).get('readiness_poll_interval_s',.5))
    if not math.isfinite(interval) or interval<=0:
        raise ValueError('readiness_poll_interval_s must be finite and positive')
    rclpy.init(args=['--ros-args','-p','use_sim_time:='+str(config.get('use_sim_time',True)).lower()])
    node=rclpy.create_node('mapping_runtime_readiness')
    buffer=Buffer();listener=TransformListener(buffer,node)
    data={};peers={}
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions=[node.create_subscription(String,topic,
        lambda msg,k=key:data.update({k:json.loads(msg.data)}),qos)
        for key,topic in [('graph','/slam_toolbox/anchor_graph'),('slam','/joint_mapping/status')]]
    subscriptions.extend(node.create_subscription(PoseStamped,'/cooperative_rescue/peer_pose/'+robot,
        lambda msg,r=robot:peers.update({r:msg}),1) for robot in robots)
    from edgeai_nav.lifecycle_readiness import LifecycleReadiness
    settings=config.get('stage_management',{})
    names=['/'+r+'/'+name for r in robots for name in ('bt_navigator','recovery_costmap/recovery_costmap')]
    probe=LifecycleReadiness(node,names,poll_s=interval,
        query_timeout_s=settings.get('lifecycle_query_timeout_s',2.),
        retry_s=settings.get('lifecycle_retry_interval_s',1.),
        event=lambda phase,**data:print(phase+': '+json.dumps(data),flush=True))
    reason='Waiting for mapper graphs and navigation'
    deadline=time.monotonic()+timeout
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            missing=probe.tick()
            sources={n.get('robot_id') for n in data.get('graph',{}).get('nodes',[])}
            aligned=data.get('slam',{}).get('alignment_accepted',False)
            now=node.get_clock().now()
            peer_ready=all(r in peers and -.2<=(now-Time.from_msg(peers[r].header.stamp)).nanoseconds/1e9<=.8
                for r in robots)
            reason=f'alignment={aligned}, scan_chains={sorted(str(r) for r in sources)}, missing_navigation={missing}, peer_obstacles_ready={peer_ready}'
            if not (aligned and set(slammers)<=sources and not missing and peer_ready):continue
            for robot in slammers:
                try:
                    tf=buffer.lookup_transform('map',robot+'/base_footprint',Time())
                    age=(now-Time.from_msg(tf.header.stamp)).nanoseconds/1e9
                    if not -.2<=age<=.8:raise ValueError('stale '+robot+' TF')
                except (TransformException,ValueError) as error:
                    reason=str(error);break
            else:
                (directory/'mapping-ready.json').write_text(json.dumps(dict(success=True,reason=reason)))
                (directory/'ready').touch()
                print('MAPPING_RUNTIME_READY: '+reason,flush=True)
                return 0
        raise TimeoutError('Mapping startup timeout: '+reason)
    except (RuntimeError,TimeoutError) as error:
        (directory/'startup-failure.json').write_text(json.dumps(dict(success=False,reason=str(error))))
        print(str(error),flush=True)
        return 1
    finally:
        probe.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--timeout',type=float,default=105.)
    args=parser.parse_args()
    raise SystemExit(main(args.directory,args.timeout))
