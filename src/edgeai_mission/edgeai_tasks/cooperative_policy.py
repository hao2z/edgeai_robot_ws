"""Small, ROS-independent geometry and joint rescue completion rules."""
import math
from itertools import combinations
from edgeai_nav.geometry import compose, relative






def cell(grid,x,y):
    info=grid.info;o=info.origin
    q=o.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    p=relative([o.position.x,o.position.y,yaw],[x,y,0.])
    u,v=math.floor(p[0]/info.resolution),math.floor(p[1]/info.resolution)
    if not (0<=u<info.width and 0<=v<info.height):return -1
    return grid.data[v*info.width+u]


def footprint_clear(grid,pose,footprint,pad=.005):
    # Sample the entire padded rectangular envelope, including its boundary.
    xs,ys=zip(*footprint);xmin,xmax=min(xs)-pad,max(xs)+pad;ymin,ymax=min(ys)-pad,max(ys)+pad
    nx=max(1,math.ceil((xmax-xmin)/(grid.info.resolution/2)))
    ny=max(1,math.ceil((ymax-ymin)/(grid.info.resolution/2)))
    for i in range(nx+1):
        for j in range(ny+1):
            p=compose(pose,[xmin+(xmax-xmin)*i/nx,ymin+(ymax-ymin)*j/ny,0.])
            if not 0<=cell(grid,*p[:2])<50:return False
    return True


def separated(a,b,footprint,pad=.04):
    xs,ys=zip(*footprint)
    corners=[(min(xs)-pad,min(ys)-pad),(max(xs)+pad,min(ys)-pad),
             (max(xs)+pad,max(ys)+pad),(min(xs)-pad,max(ys)+pad)]
    polygons=[[compose(p,[x,y,0.])[:2] for x,y in corners] for p in (a,b)]
    for polygon in polygons:
        for u,v in zip(polygon,polygon[1:]+polygon[:1]):
            axis=[u[1]-v[1],v[0]-u[0]]
            ranges=[[sum(x*y for x,y in zip(point,axis)) for point in shape] for shape in polygons]
            if max(ranges[0])<min(ranges[1]) or max(ranges[1])<min(ranges[0]):return True
    return False


def rescue_yaw_error(pose,target):
    """Face the target from the robot's actual position."""
    desired=math.atan2(target['y']-pose[1],target['x']-pose[0])
    return math.atan2(math.sin(pose[2]-desired),math.cos(pose[2]-desired))


def parking_pairs(grid,target,footprint,config):
    if target.get('yaw') is None:raise ValueError('Cooperative target normal not available')
    candidates=[]
    for radius in config.get('parking_radii_m',[.50,.55,.60]):
        if not math.isfinite(radius) or radius<=0:raise ValueError('Invalid cooperative parking radius')
        if radius>config['radius_m']-config['position_margin_m']+1e-6:continue
        for degrees in (range(0,360,30) if target.get('virtual') else (0,25,-25,45,-45,65,-65)):
            yaw=target['yaw']+math.radians(degrees)
            pose=[target['x']+radius*math.cos(yaw),target['y']+radius*math.sin(yaw),
                  math.atan2(-math.sin(yaw),-math.cos(yaw))]
            if footprint_clear(grid,pose,footprint,config.get('footprint_padding_m',.01)):candidates.append(pose)
    # An incumbent need not sit on a newly generated ring (e.g. normal -> group rescue).
    for pose in config.get('retained_parking_poses',[]):
        if (math.dist(pose[:2],[target['x'],target['y']])<=config['radius_m']-config['position_margin_m']
                and footprint_clear(grid,pose,footprint,config.get('footprint_padding_m',.01))
                and not any(math.dist(pose[:2],p[:2])<1e-9 for p in candidates)):
            candidates.append(pose)
    count=config.get('required_robot_count',2)
    pairs=[group for group in combinations(candidates,count)
           if all(math.dist(a[:2],b[:2])>=config['min_separation_m'] and separated(
               a,b,footprint,config.get('parking_peer_clearance_m',.08)/2)
               for a,b in combinations(group,2))]
    if not pairs:raise ValueError('No clear, separated cooperative parking pair')
    return pairs


class JointDwell:
    def __init__(self,radius,duration,max_gap=.5,robot_count=2):
        self.radius,self.duration=radius,duration;self.start=None;self.last=None
        self.max_gap=max_gap
        self.robot_count=robot_count

    def awaiting_data(self,now,max_gap=None):
        """Hold recent confirmed evidence during callback skew; never advance it."""
        keep=self.last is not None and 0<=now-self.last<=(self.max_gap if max_gap is None else max_gap)
        if not keep:self.start=self.last=None
        return keep

    def update(self,stamp,distances,valid=True):
        if (not valid or len(distances)!=self.robot_count or not all(math.isfinite(d) and d<=self.radius for d in distances)
                or (self.last is not None and (stamp<self.last or stamp-self.last>self.max_gap))):
            self.start=None;self.last=stamp;return False
        if self.start is None:self.start=stamp
        self.last=stamp
        return stamp-self.start>=self.duration
