"""Final draft Stage 2 rules and sequential planning on the frozen Stage 1 map."""
from dataclasses import dataclass
from itertools import permutations
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .drive_odometry import axle_goal
from .fleet import PEER_FRONT, PEER_REAR, PEER_HALF_WIDTH
from .midterm_policy import footprint_clear
from .motion_safety import clearance
from .stage_contract import Target


RADIUS = {'normal': .50, 'cooperative': .70}
DWELL = 10.


class SharedHold:
    """Only simultaneous, fresh observations of the same assigned group count."""
    def __init__(self, target, *, max_age=.25, max_gap=.25, linear=.02, angular=.03):
        if target.required_robots != (2 if target.kind == 'cooperative' else 1):
            raise ValueError('Wrong Stage 2 team size')
        self.target, self.radius = target, RADIUS[target.kind]
        self.max_age, self.max_gap, self.linear, self.angular = max_age, max_gap, linear, angular
        if not all(math.isfinite(x) and x > 0 for x in (max_age, max_gap, linear, angular)):
            raise ValueError('Invalid dwell tolerances')
        self.since = self.last = self.key = None
        self.previous = {}

    def update(self, now, assignment, states):
        ids = tuple(sorted(s.robot_id for s in states))
        key = (assignment, ids)
        valid = (bool(assignment) and len(ids) == len(set(ids)) == self.target.required_robots
                 and math.isfinite(now) and now >= 0 and all(
                     s.usable(now, self.max_age) and s.status == 'holding'
                     and abs(s.linear_mps) < self.linear and abs(s.angular_radps) < self.angular
                     and math.hypot(s.x_m-self.target.x_m, s.y_m-self.target.y_m) <= self.radius
                     for s in states))
        if (not valid or key != self.key or self.last is None or not 0 <= now-self.last <= self.max_gap
                or any(not 0 <= s.sample_s-self.previous[s.robot_id] <= self.max_gap for s in states)):
            self.since = None
        self.last = now
        self.key = key if valid else None
        self.previous = {s.robot_id:s.sample_s for s in states} if valid else {}
        if not valid:
            return False
        if self.since is None:
            self.since = now
        # A cached odom message never advances the measured end of a hold.
        return min(self.previous.values()) - self.since >= DWELL


@dataclass(frozen=True)
class Slot:
    pose: tuple
    approach: tuple


@dataclass(frozen=True)
class Plan:
    target: Target
    robots: tuple
    slots: tuple
    cost: float


def segment_distance(point, slot):
    a, b = np.array(slot.approach[:2]), np.array(slot.pose[:2])
    t = np.clip(np.dot(point-a, b-a)/np.dot(b-a, b-a), 0., 1.)
    return float(np.linalg.norm(point-(a+t*(b-a))))


class ParkingPlanner:
    """Route costs at the axle. Scoring and docking remain at the chassis centre."""
    def __init__(self, bundle, planner_radius=.32):
        self.grid = bundle['map_data']
        self.origin = np.array(bundle['origin'][:2])
        self.res = bundle['resolution']
        self.radius = planner_radius
        self.free = distance_transform_edt(self.grid == 0)*self.res >= planner_radius
        yy, xx = np.indices(self.grid.shape)
        self.x, self.y = self.origin[0]+(xx+.5)*self.res, self.origin[1]+(yy+.5)*self.res
        self.targets = [Target.from_marker(t) for t in bundle['targets']]
        self.slots = {t.target_id:self.parking(t, row['normal']) for t,row in zip(self.targets,bundle['targets'])}
        self.entry_cost = {slot: self.entry_offset_cost(slot)
                           for slots in self.slots.values() for slot in slots}

    def entry_offset_cost(self, slot):
        x, y, heading = slot.approach
        clearance_cost = 0.
        for offset in (-.05, .05):
            sample = dict(x=x-offset*math.sin(heading), y=y+offset*math.cos(heading),
                          yaw=heading, valid=True)
            if not dock_entry_clear(self.grid, self.res, self.origin, sample, slot):
                clearance_cost += .35
        return clearance_cost

    def cell(self, xy):
        col, row = np.floor((np.asarray(xy)-self.origin)/self.res).astype(int)
        if 0 <= row < self.grid.shape[0] and 0 <= col < self.grid.shape[1]:
            return int(row), int(col)
        return None

    def parking(self, target, normal):
        """Generate several approach directions and offsets, without splitting the rescue circle."""
        theta = math.atan2(normal[1], normal[0])
        cooperative = target.kind == 'cooperative'
        def generate(radii, margin):
            found = []
            # Parallel entries work in corridors. Also allow oblique entry near corners.
            for offset in (0., round(theta/(math.pi/2))*(math.pi/2)-theta, -.20, .20, math.pi/4, -math.pi/4, math.pi/2, -math.pi/2, math.pi):
                a = theta + offset
                c, s = math.cos(a), math.sin(a)
                for lateral in ((-.335, .335, -.30, .30, -.36, .36, -.265, .265, 0.) if cooperative else (0., -.12, .12)):
                    for radius in radii:
                        along = math.sqrt(radius**2 - lateral**2)
                        x = target.x_m + c*along - s*lateral
                        y = target.y_m + s*along + c*lateral
                        heading = math.remainder(a+math.pi, math.tau)
                        pose = (x, y, heading)
                        approach = (x+.55*c, y+.55*s, heading)
                        cell = self.cell(axle_goal(*approach))
                        if cell is None or not self.free[cell]:
                            continue
                        if all(footprint_clear(self.grid, self.res, self.origin,
                                (x+d*c, y+d*s, heading), margin=margin) for d in np.linspace(0., .55, 23)):
                            found.append(Slot(pose, approach))
            if not found and not cooperative:
                cn, sn = math.cos(theta), math.sin(theta)
                for radius in radii:
                    px, py = target.x_m + cn*radius, target.y_m + sn*radius
                    for dh in (math.pi/2, -math.pi/2):
                        heading = math.remainder(theta + dh, math.tau)
                        ch, sh = math.cos(heading), math.sin(heading)
                        pose = (px, py, heading)
                        approach = (px-.55*ch, py-.55*sh, heading)
                        cell = self.cell(axle_goal(*approach))
                        if cell is None or not self.free[cell]:
                            continue
                        if all(footprint_clear(self.grid, self.res, self.origin,
                                (px-d*ch, py-d*sh, heading), margin=margin) for d in np.linspace(0., .55, 23)):
                            found.append(Slot(pose, approach))
            return found
        slots = generate((.565, .535) if cooperative else (.355, .325), .05)
        if not slots and not cooperative:
            slots = generate((.385, .370, .355), .025)
        return slots

    def route_field(self, start, peers):
        """Shortest known-free route with parked peers reserved, no diagonal corner cuts."""
        free = self.free.copy()
        for x, y, heading in peers:
            dx, dy = self.x-x, self.y-y
            c, s = math.cos(heading), math.sin(heading)
            local = np.stack((c*dx+s*dy, -s*dx+c*dy), axis=-1)
            free &= clearance(local).reshape(free.shape) >= self.radius
        cell = self.cell(axle_goal(*start))
        if cell is None or not free[cell]:
            return np.full(free.shape, np.inf)
        ids = np.arange(free.size).reshape(free.shape)
        rows, cols, costs = [], [], []
        for dr,dc in ((0,1),(1,0),(1,1),(1,-1)):
            a = np.s_[:free.shape[0]-dr, max(0,-dc):free.shape[1]-max(0,dc)]
            b = np.s_[dr:, max(0,dc):free.shape[1]-max(0,-dc)]
            ok = free[a] & free[b]
            if dr and dc:
                ok &= free[a[0],b[1]] & free[b[0],a[1]]
            rows.append(ids[a][ok])
            cols.append(ids[b][ok])
            costs.append(np.full(rows[-1].shape, self.res*math.hypot(dr,dc)))
        graph = csr_matrix((np.concatenate(costs), (np.concatenate(rows),np.concatenate(cols))),
                           shape=(free.size,free.size))
        return dijkstra(graph, directed=False, indices=ids[cell]).reshape(free.shape)

    def plans(self, states, now, completed=(), excluded=(), max_age=.6, required=(), eligible=()):
        """Return the best feasible parking combination for each ordered team."""
        required = frozenset(required)
        if len({s.robot_id for s in states}) != len(states):
            raise ValueError('Duplicate robot')
        available = [i for i,s in enumerate(states) if (not eligible or s.robot_id in eligible)
                     and s.status == 'idle' and s.usable(now,max_age)]
        poses = {i:(s.x_m,s.y_m,s.yaw_rad) for i,s in enumerate(states) if s.localized}
        field_cache = {}
        def options(index, target, first=None, parked=None):
            others = [p for i,p in poses.items() if i not in (index,first)]
            if parked:
                others.append(parked.pose)
            key = (index,first,parked)
            if key not in field_cache:
                field_cache[key] = self.route_field(poses[index], others)
            field = field_cache[key]
            result = []
            for slot in self.slots[target.target_id]:
                cost = field[self.cell(axle_goal(*slot.approach))]
                if not math.isfinite(cost) or any(segment_distance(p[:2],slot)<.57 for p in others):
                    continue
                turn = abs(math.remainder(slot.pose[2]-poses[index][2], math.tau))
                result.append((float(cost)+turn*.08+self.entry_cost.get(slot, 0.),slot))
            return result

        plans = []
        for target in self.targets:
            if target.marker_id in completed:
                continue
            for team in permutations(available,target.required_robots):
                if required and not required <= {states[i].robot_id for i in team}:
                    continue
                if (target.marker_id,team) in excluded:
                    continue
                best = None
                best_first = math.inf
                first_options = sorted(options(team[0],target), key=lambda item: item[0])
                if len(team) == 1:
                    if first_options:
                        cost, slot = first_options[0]
                        best = Plan(target, team, (slot,), cost)
                else:
                    for cost,slot in first_options[:6]:
                        # The second route must remain reachable after the first parks.
                        for next_cost,second in options(team[1],target,team[0],slot):
                            separation = math.dist(slot.pose[:2],second.pose[:2])
                            if separation < .59:
                                continue
                            delta = abs(math.remainder(slot.pose[2]-second.pose[2],math.tau))
                            total = cost + next_cost + .4*delta + 2*max(0.,.66-separation)
                            if best is None or (total, cost) < (best.cost, best_first):
                                best = Plan(target,team,(slot,second),total)
                                best_first = cost
                if best:
                    plans.append((best.cost + (0.15 * best_first if len(team) > 1 else 0.), best_first, best))
        return [p for _, _, p in sorted(plans, key=lambda item: (item[0], item[1]))]


def turn_exit(grid, resolution, origin, pose, goal, peers=()):
    """Choose a bounded straight move to make room for a turn."""
    free = distance_transform_edt(grid==0)*resolution
    def room(p):
        axle = np.asarray(axle_goal(*p))
        col,row = np.floor((axle-origin)/resolution).astype(int)
        if not (0<=row<free.shape[0] and 0<=col<free.shape[1] and free[row,col]>=.46):
            return False
        for x, y, heading in peers:
            dx,dy = axle-[x,y]
            c,s = math.cos(heading),math.sin(heading)
            local = ((c*dx+s*dy, -s*dx+c*dy),)
            if clearance(local, footprint=(PEER_FRONT,PEER_REAR,PEER_HALF_WIDTH,0.))[0] < .38:
                return False
        return True
    if room(pose):
        return 0.
    x,y,a = pose
    def clearance_at_pose(p):
        axle = np.asarray(axle_goal(*p))
        col,row = np.floor((axle-origin)/resolution).astype(int)
        if not (0<=row<free.shape[0] and 0<=col<free.shape[1]):
            return 0.
        return float(free[row,col])
    start_clearance = clearance_at_pose(pose)
    candidates = []
    fallback = []
    for direction in (1.,-1.):
        for d in np.arange(.025,1.601,.025):
            p = (x+direction*d*math.cos(a), y+direction*d*math.sin(a), a)
            if not footprint_clear(grid,resolution,origin,p,margin=.03):
                break
            if room(p):
                candidates.append((math.dist(p[:2],goal[:2])+d*(1.4 if direction<0 else 1.),float(direction*d)))
                break
            cl = clearance_at_pose(p)
            if cl >= max(.40, start_clearance + .05):
                fallback.append((-cl, d, float(direction*d)))
    if candidates:
        return min(candidates)[1]
    return min(fallback)[2] if fallback else 0.


def dock_entry_clear(grid, resolution, origin, sample, slot):
    """Validate the actual close-range entry after Nav2 returns a terminal result."""
    if not sample or not sample['valid']:
        return False
    x,y,a = sample['x'],sample['y'],sample['yaw']
    if (math.dist((x,y),slot.approach[:2])>.12 or
            abs(math.remainder(a-slot.approach[2], math.tau))>.30):
        return False
    dx,dy = slot.pose[0]-x,slot.pose[1]-y
    heading = math.atan2(dy,dx)
    if abs(math.remainder(heading-a,math.tau))>.4:
        return False
    return all(footprint_clear(grid,resolution,origin,(x+t*dx,y+t*dy,heading),margin=.05)
               for t in np.linspace(0.,1.,30))
