"""Peer footprint observations from shared AMCL estimates, never Gazebo truth."""
import math
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from .motion_safety import PEER_FRONT, PEER_REAR, PEER_HALF_WIDTH


def robot_markers(samples, stamp):
    """All robots in the common map, without merging their same-named TF trees."""
    result=MarkerArray()
    clear=Marker();clear.action=Marker.DELETEALL;result.markers.append(clear)
    for index,state in enumerate(samples):
        if not state or not all(math.isfinite(state[k]) for k in ('x','y','yaw')):continue
        for kind in ('body','heading','label'):
            m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns=f'robot{index+1}';m.id=len(result.markers)
            m.action=Marker.ADD;m.lifetime.sec=2
            m.pose.position.x=state['x'];m.pose.position.y=state['y'];m.pose.position.z=.12
            m.pose.orientation.z=math.sin(state['yaw']/2);m.pose.orientation.w=math.cos(state['yaw']/2)
            m.color.r,m.color.g,m.color.b=((1.,.2,.15),(.1,.5,1.),(.2,.8,.25),(1.,.68,.04))[index]
            m.color.a=1. if state['valid'] else .35
            if kind=='body':
                m.type=Marker.CUBE;m.scale.x=.44;m.scale.y=.34;m.scale.z=.15
            elif kind=='heading':
                m.type=Marker.ARROW;m.scale.x=.45;m.scale.y=.06;m.scale.z=.06;m.pose.position.z=.25
            else:
                m.type=Marker.TEXT_VIEW_FACING;m.scale.z=.18;m.pose.position.z=.5
                m.text=f'robot{index+1}'+('' if state['valid'] else ' (pose stale)')
            result.markers.append(m)
    return result


def peer_scan(own, peer, stamp, *, rays=360):
    scan=LaserScan();scan.header.frame_id='base_footprint';scan.header.stamp=stamp
    scan.angle_min=-math.pi;scan.angle_increment=2*math.pi/rays;scan.angle_max=scan.angle_min+(rays-1)*scan.angle_increment
    scan.range_min=.02;scan.range_max=10.;scan.scan_time=.1
    # Ray/box intersection in the peer's coordinates. Inflate for localization.
    heading=peer['yaw'];c,s=math.cos(heading),math.sin(heading)
    dx,dy=own['x']-peer['x'],own['y']-peer['y']
    origin=np.array([c*dx+s*dy,-s*dx+c*dy])
    angles=scan.angle_min+np.arange(rays)*scan.angle_increment+own['yaw']-heading
    directions=np.c_[np.cos(angles),np.sin(angles)]
    near=np.full(rays,-np.inf);far=np.full(rays,np.inf)
    for axis,bounds in enumerate([(-PEER_REAR,PEER_FRONT),(-PEER_HALF_WIDTH,PEER_HALF_WIDTH)]):
        parallel=abs(directions[:,axis])<1e-9
        denominator=np.where(parallel,1.,directions[:,axis])
        a=(bounds[0]-origin[axis])/denominator;b=(bounds[1]-origin[axis])/denominator
        near=np.maximum(near,np.where(parallel,-np.inf,np.minimum(a,b)))
        far=np.minimum(far,np.where(parallel,np.inf,np.maximum(a,b)))
        far[parallel & ((origin[axis]<bounds[0]) | (origin[axis]>bounds[1]))]=-np.inf
    hit=(far>=np.maximum(near,0))&(near<10)
    scan.ranges=np.where(hit,np.maximum(near,.02),np.inf).astype(float).tolist()
    return scan


def fleet_scan(samples, index, stamp, *, rays=360):
    """Nearest peer envelope on each ray, in this robot's local frame."""
    scans = [peer_scan(samples[index], other, stamp, rays=rays)
             for i, other in enumerate(samples) if i != index]
    if len(scans) > 1:
        scans[0].ranges = np.minimum.reduce([s.ranges for s in scans]).tolist()
    return scans[0]
