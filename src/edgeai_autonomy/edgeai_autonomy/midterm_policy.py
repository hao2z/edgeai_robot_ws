"""Pure midterm rules shared by the coordinator and independent tests."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, label
from .motion_safety import FRONT, REAR, HALF_WIDTH, SAFETY_MARGIN, AXLE_X

# NavFn searches at drive_axle; parking must satisfy the same inflated circle.
GLOBAL_PLANNER_RADIUS = .32


def rescue_arrival(sample, target, parking, peer=None, reserved_pose=None):
    """Stop inside the rescue region; cooperative parking must leave room for a peer."""
    if not sample or not sample['valid']:
        return False
    position=(sample['x'],sample['y'])
    values=(*position,sample['yaw'],sample.get('position_sigma_m',0.))
    if not all(math.isfinite(v) for v in values):
        return False
    margin=max(.10,2*sample.get('position_sigma_m',0.))
    if math.dist(position,target['center'])>target['radius']-margin:
        return False
    if target.get('precise_parking',False):
        angle=math.atan2(math.sin(sample['yaw']-parking[2]),math.cos(sample['yaw']-parking[2]))
        if math.dist(position,parking[:2])>.035 or abs(angle)>.20:
            return False
    if target['type']=='cooperative':
        angle=math.atan2(math.sin(sample['yaw']-parking[2]),math.cos(sample['yaw']-parking[2]))
        if math.dist(position,parking[:2])>.12 or abs(angle)>.30:
            return False
        if not peer or not peer['valid']:
            return False
        if not all(math.isfinite(peer[key]) for key in ('x','y')):
            return False
        if math.dist(position,(peer['x'],peer['y']))<.65:
            return False
        if reserved_pose is not None and math.dist(position,reserved_pose[:2])<.65:
            return False
    return True


class NavigationProgress:
    """Simulation-time budget with best-so-far progress, so oscillation cannot reset it."""
    def __init__(self, stamp, timeout=150., stall_timeout=20.):
        self.start=self.last_progress=stamp
        self.best=math.inf
        self.timeout,self.stall_timeout=timeout,stall_timeout

    def update(self, stamp, distance):
        # NavigateToPose emits zero before its first path is available (and in
        # some recovery transitions). Arrival is checked separately from this watchdog.
        if math.isfinite(distance) and distance>.01 and distance<self.best-.03:
            self.best,self.last_progress=distance,stamp
        if stamp-self.start>=self.timeout:return 'navigation_timeout'
        if stamp-self.last_progress>=self.stall_timeout:return 'no_progress'
        return None


def footprint_clear(grid, resolution, origin, pose, margin=SAFETY_MARGIN):
    """Rasterized padded chassis; out-of-map and unknown cells are not free."""
    x,y,heading=pose;c,s=math.cos(heading),math.sin(heading)
    padding=margin+resolution/math.sqrt(2)
    corners=np.array([[a,b] for a in (-REAR-padding,FRONT+padding) for b in (-HALF_WIDTH-padding,HALF_WIDTH+padding)])
    world=corners @ np.array([[c,s],[-s,c]]) + [x,y]
    lo=np.floor((world.min(axis=0)-origin)/resolution).astype(int)
    hi=np.floor((world.max(axis=0)-origin)/resolution).astype(int)
    if np.any(lo<0) or hi[0]>=grid.shape[1] or hi[1]>=grid.shape[0]:return False
    rows,cols=np.mgrid[lo[1]:hi[1]+1,lo[0]:hi[0]+1]
    dx=origin[0]+(cols+.5)*resolution-x;dy=origin[1]+(rows+.5)*resolution-y
    forward=c*dx+s*dy;left=-s*dx+c*dy
    inside=(forward>=-REAR-padding)&(forward<=FRONT+padding)&(abs(left)<=HALF_WIDTH+padding)
    cells=grid[rows,cols]
    return not np.any(inside & ((cells<0)|(cells>25)))


def departure_plan(grid, resolution, origin, pose, force=False, distance=.25):
    """Preflight the requested straight departure in known free space."""
    x,y,heading=pose;c,s=math.cos(heading),math.sin(heading)
    axle=(x+AXLE_X*c,y+AXLE_X*s)
    turns=[(axle[0]-AXLE_X*math.cos(a),axle[1]-AXLE_X*math.sin(a),a)
           for a in np.linspace(heading,heading+2*math.pi,49)]
    if not force and all(footprint_clear(grid,resolution,origin,p) for p in turns):return {'needed':False}
    path=[(x+d*c,y+d*s,heading) for d in np.linspace(0.,distance,math.ceil(distance/.01)+1)]
    clear=all(footprint_clear(grid,resolution,origin,p) for p in path)
    return {'needed':True,'goal':path[-1] if clear else None}


def route_available(grid, resolution, origin, start, goal):
    """Connectivity of the inflated Nav2 costmap."""
    components,_=label((grid>=0)&(grid<99))
    cells=[]
    for point in (start,goal):
        col,row=np.floor((np.asarray(point)-origin)/resolution).astype(int)
        if not (0<=row<grid.shape[0] and 0<=col<grid.shape[1]):return False
        cells.append(int(components[row,col]))
    return cells[0]!=0 and cells[0]==cells[1]


class ContinuousHold:
    def __init__(self, radius, seconds=10.):
        self.radius,self.seconds,self.since,self.last=radius,seconds,None,None

    def update(self, stamp, distances, valid=True):
        # A sample gap cannot certify the unobserved interval.
        continuous=self.last is None or 0 <= stamp-self.last <= .5
        self.last=stamp
        if (not valid or not math.isfinite(stamp) or not distances
                or any(not math.isfinite(d) or d < 0 or d > self.radius for d in distances)
                or not continuous):
            self.since=None
            return False
        if self.since is None:self.since=stamp
        return stamp-self.since>=self.seconds


def parking_candidates(grid, resolution, origin, target, count):
    """Derive positions from allowed Part 2 target coordinates and prepared map."""
    free=(grid>=0)&(grid<=25)
    clearance=distance_transform_edt(free)*resolution
    center=np.asarray(target['center']);radius=target['radius']-.13
    candidates=[]
    for angle in np.linspace(0,2*math.pi,64,endpoint=False):
        p=center+radius*np.array([math.cos(angle),math.sin(angle)])
        # Approach the printed face: S1 from south, C1 from north.
        if (p[1]-center[1])*(1 if target['type']=='cooperative' else -1)<.18:continue
        # Rescue does not require facing the marker. Align with the corridor
        # to avoid diagonal parking that blocks the second robot's arrival.
        heading=-math.pi/2
        axle=p+AXLE_X*np.array([math.cos(heading),math.sin(heading)])
        col,row=np.floor((axle-np.asarray(origin))/resolution).astype(int)
        # Reserve two cells for rasterization and small localization error.
        if not (0<=row<grid.shape[0] and 0<=col<grid.shape[1]
                and clearance[row,col]>=GLOBAL_PLANNER_RADIUS+2*resolution):continue
        # Guard envelope plus the Nav2 5 cm padding and 3 cm reserve.
        if not footprint_clear(grid,resolution,origin,(*p,heading),margin=.08):continue
        candidates.append((float(p[0]),float(p[1]),heading))
    if count==1:return [(p,) for p in sorted(candidates,key=lambda p:abs(p[0]-center[0]))]
    pairs=[]
    for a in candidates:
        for b in candidates:
            # Keep 10 cm beyond the arrival rule for tracking/localization
            # error; otherwise Nav2 can succeed at a slot that fails reservation.
            if a[0]>=b[0] or math.dist(a[:2],b[:2])<.75:continue
            pairs.append((a,b))
    return sorted(pairs,key=lambda pair:abs(pair[0][1]-pair[1][1])+abs((pair[0][0]+pair[1][0])/2-center[0]))
