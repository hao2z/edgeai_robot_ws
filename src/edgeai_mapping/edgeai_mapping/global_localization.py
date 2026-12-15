"""Prior-free global localization: match one laser scan against a saved map.

Used when a session reuses an earlier map but must not rely on any earlier
pose (robots may have been carried or placed anywhere). Every free map cell
and heading is scored coarse-to-fine by the fraction of scan endpoints that
land on (or next to) an occupied cell. The result is only a seed for the
regular localizer, which then has to converge and pass its scan-match check.

An arena with symmetric structure can match equally well in several places;
then the best and the best *distinct* candidate score alike and the result is
reported as ambiguous instead of guessing.
"""
import math
from pathlib import Path

import numpy as np
import yaml


def load_map(yaml_path):
    """Return (occupied bool[H,W], free bool[H,W], resolution, origin[x,y,yaw]); row 0 = lowest y."""
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    image = read_pgm(yaml_path.parent/meta['image'])[::-1]
    p = image/255. if meta.get('negate', 0) else (255.-image)/255.
    occupied = p > float(meta.get('occupied_thresh', .65))
    free = p < float(meta.get('free_thresh', .25))
    return occupied, free, float(meta['resolution']), [float(v) for v in meta['origin']]


def read_pgm(path):
    data = Path(path).read_bytes()
    if data[:2] != b'P5':
        raise ValueError('Only binary PGM (P5) maps are supported: '+str(path))
    fields, position = [], 2
    while len(fields) < 3:
        while data[position:position+1].isspace():
            position += 1
        if data[position:position+1] == b'#':
            position = data.index(b'\n', position)+1
            continue
        end = position
        while not data[end:end+1].isspace():
            end += 1
        fields.append(int(data[position:end]))
        position = end
    width, height, maximum = fields
    position += 1
    if maximum > 255:
        raise ValueError('16-bit PGM maps are not supported')
    return np.frombuffer(data, np.uint8, width*height, position).reshape(height, width).astype(float)


def dilate(mask, radius_cells):
    result = mask.copy()
    reach = int(math.ceil(radius_cells))
    height, width = mask.shape
    for dy in range(-reach, reach+1):
        for dx in range(-reach, reach+1):
            if (dx or dy) and dx*dx+dy*dy <= radius_cells*radius_cells:
                shifted = np.zeros_like(mask)
                shifted[max(dy, 0):height+min(dy, 0), max(dx, 0):width+min(dx, 0)] = \
                    mask[max(-dy, 0):height+min(-dy, 0), max(-dx, 0):width+min(-dx, 0)]
                result |= shifted
    return result


def scan_points(ranges, angle_min, angle_increment, range_min, range_max, laser_in_base, maximum=180):
    """Valid endpoints in the robot base frame (N x 2), at most `maximum` evenly spaced."""
    ranges = np.asarray(ranges, float)
    angles = angle_min+np.arange(len(ranges))*angle_increment
    valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    ranges, angles = ranges[valid], angles[valid]
    if len(ranges) > maximum:
        keep = np.linspace(0, len(ranges)-1, maximum).round().astype(int)
        ranges, angles = ranges[keep], angles[keep]
    x, y, yaw = laser_in_base
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = ranges*np.cos(angles), ranges*np.sin(angles)
    return np.column_stack([x+c*lx-s*ly, y+s*lx+c*ly])


def obstacle_distance(occupied, resolution, reach_m):
    """Euclidean distance (m) from each cell centre to the nearest occupied cell, capped at reach_m."""
    reach = int(math.ceil(reach_m/resolution))
    distance = np.full(occupied.shape, np.inf)
    height, width = occupied.shape
    for dy in range(-reach, reach+1):
        for dx in range(-reach, reach+1):
            step = math.hypot(dx, dy)*resolution
            if step > reach_m:
                continue
            shifted = np.zeros_like(occupied)
            shifted[max(dy, 0):height+min(dy, 0), max(dx, 0):width+min(dx, 0)] = \
                occupied[max(-dy, 0):height+min(-dy, 0), max(-dx, 0):width+min(-dx, 0)]
            distance[shifted] = np.minimum(distance[shifted], step)
    return distance


def transform(poses, points):
    """World coordinates (K x N) of base-frame points for each pose."""
    poses = np.atleast_2d(poses)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    return (poses[:, :1]+c*points[None, :, 0]-s*points[None, :, 1],
            poses[:, 1:2]+s*points[None, :, 0]+c*points[None, :, 1])


class Field:
    """Endpoint likelihood exp(-d^2/2 sigma^2) of the distance d to the nearest mapped obstacle.

    Endpoints off the map or more than 3 sigma from any obstacle score 0.
    """

    def __init__(self, occupied, resolution, origin, sigma_m):
        if abs(origin[2]) > 1e-6:
            raise ValueError('Rotated map origins are not supported')
        self.resolution, self.origin = resolution, origin
        distance = obstacle_distance(occupied, resolution, 3*sigma_m)
        self.values = np.exp(-.5*(distance/sigma_m)**2).astype(np.float32)

    def lookup(self, grid, wx, wy):
        col = np.floor((wx-self.origin[0])/self.resolution).astype(int)
        row = np.floor((wy-self.origin[1])/self.resolution).astype(int)
        height, width = grid.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        values = np.zeros(col.shape, grid.dtype)
        values[inside] = grid[row[inside], col[inside]]
        return values

    def score(self, poses, points):
        """Mean endpoint likelihood for each pose (K x 3) of the same point set (N x 2)."""
        return self.lookup(self.values, *transform(poses, points)).mean(axis=1)


class RayCheck:
    """Fraction of beams whose free stretch crosses a mapped obstacle.

    People or robots that are not on the map only shorten a beam; a beam that
    passes through a mapped wall means the pose is wrong. The last `margin_m`
    before each endpoint is not checked (the endpoint itself sits on a wall).
    """

    def __init__(self, occupied, resolution, origin, points, laser_xy, step_m=.04, margin_m=.25):
        self.occupied, self.resolution, self.origin = occupied, resolution, origin
        samples, owners = [], []
        laser = np.asarray(laser_xy, float)
        for index, point in enumerate(points):
            length = float(np.hypot(*(point-laser)))
            for distance in np.arange(step_m, length-margin_m, step_m):
                samples.append(laser+(point-laser)*distance/length)
                owners.append(index)
        self.samples = np.array(samples).reshape(-1, 2)
        self.owners = np.array(owners, int)
        self.beams = len(points)

    def crossing(self, pose):
        if not len(self.samples):
            return 0.
        wx, wy = transform(pose, self.samples)
        col = np.floor((wx[0]-self.origin[0])/self.resolution).astype(int)
        row = np.floor((wy[0]-self.origin[1])/self.resolution).astype(int)
        height, width = self.occupied.shape
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        hit = np.zeros(len(col), bool)
        hit[inside] = self.occupied[row[inside], col[inside]]
        return float(np.unique(self.owners[hit]).size/self.beams)


def candidate_cells(free, occupied, resolution, origin, clearance_m, stride_m):
    """World xy of free cells at least `clearance_m` from any occupied cell, on a `stride_m` grid."""
    blocked = dilate(occupied, clearance_m/resolution)
    step = max(1, int(round(stride_m/resolution)))
    rows, cols = np.nonzero(free & ~blocked)
    keep = (rows % step == 0) & (cols % step == 0)
    rows, cols = rows[keep], cols[keep]
    return np.column_stack([origin[0]+(cols+.5)*resolution, origin[1]+(rows+.5)*resolution])


def angle_difference(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def localize(occupied, free, resolution, origin, points, *, laser_xy=(0., 0.), clearance_m=.15,
             coarse_stride_m=.05, coarse_angle_deg=2., keep=40, separation_m=.40, separation_deg=25.,
             crossing_weight=1., min_score=.50, min_margin=.08):
    """Coarse-to-fine global search. Returns a dict with pose, score, runner-up and the decision.

    score = mean endpoint likelihood - crossing_weight * fraction of beams that pass
    through a mapped obstacle (laser at `laser_xy` in the base frame).
    """
    if len(points) < 30:
        raise ValueError('Too few valid scan points for global localization: %d' % len(points))
    coarse = Field(occupied, resolution, origin, .08)
    fine = Field(occupied, resolution, origin, .03)
    rays = RayCheck(occupied, resolution, origin, points, laser_xy)
    cells = candidate_cells(free, occupied, resolution, origin, clearance_m, coarse_stride_m)
    if not len(cells):
        raise ValueError('Map has no free cells for global localization')
    angles = np.radians(np.arange(0., 360., coarse_angle_deg))
    sample = points[np.linspace(0, len(points)-1, min(len(points), 90)).round().astype(int)]
    scored = []
    for yaw in angles:
        poses = np.column_stack([cells, np.full(len(cells), yaw)])
        values = coarse.score(poses, sample)
        top = np.argsort(values)[-keep:]
        scored.extend((float(values[i]), poses[i]) for i in top)
    scored.sort(key=lambda item: -item[0])
    seeds = []
    for value, pose in scored:
        if all(math.dist(pose[:2], seed[:2]) > coarse_stride_m*1.5 or
               angle_difference(pose[2], seed[2]) > math.radians(coarse_angle_deg*1.5) for seed in seeds):
            seeds.append(pose)
        if len(seeds) >= keep:
            break
    # Refinement moves a seed by up to ~0.15 m, so re-check that the base still sits
    # on a free cell at least `clearance_m` from any obstacle (or drop the candidate).
    allowed = free & ~dilate(occupied, clearance_m/resolution)

    def placeable(pose):
        col = int(math.floor((pose[0]-origin[0])/resolution))
        row = int(math.floor((pose[1]-origin[1])/resolution))
        return 0 <= row < allowed.shape[0] and 0 <= col < allowed.shape[1] and bool(allowed[row, col])

    refined = []
    for seed in seeds:
        best = np.array(seed, float)
        for span, step, angle_span, angle_step in ((.12, .03, 4., 1.), (.03, .01, 1., .25)):
            offsets = np.arange(-span, span+1e-9, step)
            turns = np.radians(np.arange(-angle_span, angle_span+1e-9, angle_step))
            grid = np.array([[best[0]+dx, best[1]+dy, best[2]+da] for dx in offsets for dy in offsets for da in turns])
            values = fine.score(grid, points)
            best = grid[int(np.argmax(values))]
        if placeable(best):
            likelihood = float(fine.score(best, points)[0])
            crossing = rays.crossing(best)
            refined.append((likelihood-crossing_weight*crossing, best, likelihood, crossing))
    if not refined:
        raise ValueError('No global localization candidate keeps the robot in free space')
    refined.sort(key=lambda item: -item[0])
    score, pose, likelihood, crossing = refined[0]
    runner = next(((value, other) for value, other, *_ in refined[1:]
                   if math.dist(other[:2], pose[:2]) > separation_m
                   or angle_difference(other[2], pose[2]) > math.radians(separation_deg)), (0., None))
    pose = [float(pose[0]), float(pose[1]), math.atan2(math.sin(pose[2]), math.cos(pose[2]))]
    result = dict(pose=pose, score=score, likelihood=likelihood, crossing=crossing, runner_up_score=runner[0],
                  runner_up_pose=None if runner[1] is None else [float(v) for v in runner[1]],
                  points=int(len(points)), candidates=int(len(cells)))
    if score < min_score:
        result['reason'] = 'best match %.2f below %.2f' % (score, min_score)
    elif score-runner[0] < min_margin:
        result['reason'] = 'ambiguous: runner-up %.2f within %.2f of best %.2f' % (runner[0], min_margin, score)
    result['accepted'] = 'reason' not in result
    return result
