"""Geometry shared by perception, exploration and tests; no simulator truth."""
import math
import heapq
import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation


def matrix(transform):
    q, t = transform.rotation, transform.translation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rescue_goal(target, standoff):
    position = np.array(target['position'])
    normal = np.array(target['normal'][:2], dtype=float)
    length = np.linalg.norm(normal)
    if length < 0.7:
        raise ValueError('Marker is not sufficiently vertical for the practice rescue geometry')
    normal /= length
    goal = position[:2] + normal*standoff
    return float(goal[0]), float(goal[1]), math.atan2(-normal[1], -normal[0])


def mask_peers(data, resolution, origin, peer_starts):
    """Mark known stationary peer envelopes as occupied on a copy of the grid."""
    grid = np.asarray(data)
    if not peer_starts:
        return grid
    from .fleet import PEER_FRONT, PEER_REAR, PEER_HALF_WIDTH
    masked = grid.copy()
    height, width = masked.shape
    for pose in peer_starts.values():
        px, py, pyaw = float(pose[0]), float(pose[1]), float(pose[2])
        radius = math.hypot(max(PEER_FRONT, PEER_REAR), PEER_HALF_WIDTH)
        c0 = max(0, math.floor((px - radius - origin[0]) / resolution))
        c1 = min(width - 1, math.ceil((px + radius - origin[0]) / resolution))
        r0 = max(0, math.floor((py - radius - origin[1]) / resolution))
        r1 = min(height - 1, math.ceil((py + radius - origin[1]) / resolution))
        if r0 > r1 or c0 > c1:
            continue
        rr, cc = np.mgrid[r0:r1 + 1, c0:c1 + 1]
        wx = origin[0] + (cc + 0.5) * resolution - px
        wy = origin[1] + (rr + 0.5) * resolution - py
        cos_y, sin_y = math.cos(pyaw), math.sin(pyaw)
        lx = cos_y * wx + sin_y * wy
        ly = -sin_y * wx + cos_y * wy
        inside = (lx >= -PEER_REAR) & (lx <= PEER_FRONT) & (np.abs(ly) <= PEER_HALF_WIDTH)
        masked[rr[inside], cc[inside]] = 100
    return masked


def clearance_at(data, resolution, origin, position):
    """Known-free clearance at the current pose; unknown is not safe space."""
    if position is None:
        return 0.0
    row = math.floor((position[1]-origin[1])/resolution)
    col = math.floor((position[0]-origin[0])/resolution)
    grid = np.asarray(data)
    if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]):
        return 0.0
    free = (grid >= 0) & (grid <= 25)
    return float(ndimage.distance_transform_edt(free)[row,col]*resolution)


def frontier_goals(data, resolution, origin, robot, visited, clearance=0.40, blocked_goals=(), segment_length=.9, axle_offset=0., min_frontier_cells=3, distance_power=1.0, heading_weight=0.0, min_opening_m=0.):
    """Cluster free/unknown boundaries; choose reachable, cleared observation cells.

    All inputs are live occupancy-grid data. There are no arena coordinates or
    saved reference maps. Unknown cells are excluded from the travel space.
    """
    grid = np.asarray(data)
    free, unknown = (grid >= 0) & (grid <= 25), grid < 0
    safe = ndimage.distance_transform_edt(free)*resolution >= clearance
    components, _ = ndimage.label(safe, np.ones((3, 3)))
    yy, xx = np.where(safe)
    if not len(xx):
        return []
    wx, wy = origin[0]+(xx+0.5)*resolution, origin[1]+(yy+0.5)*resolution
    rx, ry = planning_position(robot, axle_offset)
    nearest = np.argmin((wx-rx)**2+(wy-ry)**2)
    seed = (int(yy[nearest]), int(xx[nearest]))
    reachable = components[yy, xx] == components[yy[nearest], xx[nearest]]
    xx, yy, wx, wy = xx[reachable], yy[reachable], wx[reachable], wy[reachable]
    frontiers = free & ndimage.binary_dilation(unknown)
    labels, count = ndimage.label(frontiers, np.ones((3, 3)))
    candidates = []
    for label in range(1, count+1):
        fy, fx = np.where(labels == label)
        if len(fx) < max(4, min_frontier_cells):
            continue
        # Measure the entire connected boundary before splitting it into scoring
        # patches. A diagonal opening can span more than its cell count suggests.
        if min_opening_m and resolution*math.hypot(np.ptp(fx)+1, np.ptp(fy)+1) < min_opening_m:
            continue
        # A single frontier may wrap around a room: its centroid can be in
        # already explored space. Split it spatially before choosing viewpoints.
        bins = np.c_[fx//max(1, round(0.6/resolution)), fy//max(1, round(0.6/resolution))]
        for patch in np.unique(bins, axis=0):
            selected = np.all(bins == patch, axis=1)
            if selected.sum() < min_frontier_cells:
                continue
            cx = origin[0]+(fx[selected].mean()+0.5)*resolution
            cy = origin[1]+(fy[selected].mean()+0.5)*resolution
            distance = (wx-cx)**2+(wy-cy)**2
            index = int(np.argmin(distance))
            x, y = float(wx[index]), float(wy[index])
            travel = math.hypot(x-robot[0], y-robot[1])
            if travel < 0.45 or distance[index] > 0.9**2 or any(math.hypot(x-v[0], y-v[1]) < 0.55 for v in visited):
                continue
            score = int(selected.sum())*resolution/(0.5+travel**distance_power)
            candidates.append({'x': x, 'y': y, 'yaw': math.atan2(cy-y, cx-x),
                               'score': score, 'frontier_cells': int(selected.sum())})
    # A visited transit cell is still a valid route to an unvisited frontier.
    # Candidate destinations above are filtered; filtering the short waypoint
    # again would strand exploration behind a shared corridor.
    return incremental_goals(safe, seed, resolution, origin, robot, blocked_goals, candidates,
                             segment_length=segment_length, axle_offset=axle_offset,
                             distance_power=distance_power, heading_weight=heading_weight)


def observation_goals(data, resolution, origin, robot, visited, hints, clearance=0.40, standoff=1.0, blocked_goals=(), segment_length=.9, axle_offset=0.):
    """Seek a better view of image-derived, unconfirmed marker hypotheses.

    Hints cannot certify targets. Snap proposed front-facing viewpoints to
    known cleared space, and use the same bounded safe paths as exploration.
    """
    grid = np.asarray(data)
    safe = ndimage.distance_transform_edt((grid >= 0) & (grid <= 25))*resolution >= clearance
    yy, xx = np.where(safe)
    if not len(xx):
        return []
    wx, wy = origin[0]+(xx+0.5)*resolution, origin[1]+(yy+0.5)*resolution
    rx, ry = planning_position(robot, axle_offset)
    nearest = np.argmin((wx-rx)**2+(wy-ry)**2)
    seed = (int(yy[nearest]), int(xx[nearest]))
    candidates = []
    for hint in hints:
        try:
            x, y, heading = rescue_goal(hint, standoff)
        except ValueError:
            continue
        distance = (wx-x)**2+(wy-y)**2
        index = int(np.argmin(distance))
        if distance[index] > 0.6**2:
            continue
        x, y = float(wx[index]), float(wy[index])
        if any(math.hypot(x-v[0], y-v[1]) < 0.45 for v in visited):
            continue
        candidates.append({'x': x, 'y': y, 'yaw': math.atan2(hint['position'][1]-y, hint['position'][0]-x),
                           'score': 1/(0.5+math.hypot(x-robot[0], y-robot[1])),
                           'hint_id': hint['id']})
    # Revisiting a transit segment is allowed when approaching a new viewpoint.
    candidates = axle_candidates(candidates, axle_offset)
    return incremental_goals(safe, seed, resolution, origin, robot, blocked_goals, candidates, minimum_travel=0., segment_length=segment_length, axle_offset=axle_offset)



def visible_surface_cells(data, resolution, origin, position, surface_cells, max_range=4.0):
    """360-degree visibility from an axle XY to occupied boundary cells.

    This is a camera-coverage proxy, not a marker-detection guarantee. The camera
    orbits about 0.0875 m from the axle; the centre approximation avoids relying
    on the final chassis yaw. Unknown/intermediate cells block rays. Grid DDA
    visits every crossed cell, including both sides of exact corner crossings;
    only the occupied endpoint is allowed. No scene truth is used.
    """
    grid = np.asarray(data)
    cells = np.asarray(surface_cells, dtype=int).reshape(-1, 2)
    visible = np.zeros(len(cells), dtype=bool)
    if not len(cells):
        return visible
    start = (np.asarray(position[:2])-np.asarray(origin[:2]))/resolution
    start_col, start_row = np.floor(start).astype(int)
    height, width = grid.shape
    free = (grid >= 0) & (grid <= 25)
    if not (0 <= start_row < height and 0 <= start_col < width and free[start_row,start_col]):
        return visible
    delta = cells[:, ::-1]+.5-start
    indices = np.flatnonzero(np.linalg.norm(delta, axis=1)*resolution <= max_range)
    if not len(indices):
        return visible
    delta = delta[indices]
    step = np.sign(delta).astype(int)
    with np.errstate(divide='ignore', invalid='ignore'):
        increment = np.where(delta != 0, 1/np.abs(delta), np.inf)
        border = np.floor(start)+(step > 0)
        crossing = np.where(delta != 0, (border-start)/delta, np.inf)
    col = np.full(len(indices), start_col)
    row = np.full(len(indices), start_row)
    active = np.ones(len(indices), dtype=bool)

    def clear(rr, cc):
        inside = (rr >= 0) & (rr < height) & (cc >= 0) & (cc < width)
        result = np.zeros(len(rr), dtype=bool)
        result[inside] = free[rr[inside], cc[inside]]
        return result

    # A finite ray cannot cross more than width+height grid boundaries.
    for _ in range(width+height+2):
        if not active.any():
            break
        both = np.isclose(crossing[:,0], crossing[:,1], rtol=0., atol=1e-12)
        active &= ~(both & (~clear(row, col+step[:,0]) | ~clear(row+step[:,1], col)))
        move_x = crossing[:,0] <= crossing[:,1]
        move_y = crossing[:,1] <= crossing[:,0]
        col += step[:,0]*move_x
        row += step[:,1]*move_y
        crossing[:,0] += np.where(move_x, increment[:,0], 0.)
        crossing[:,1] += np.where(move_y, increment[:,1], 0.)
        reached = active & (row == cells[indices,0]) & (col == cells[indices,1])
        visible[indices[reached]] = True
        active &= ~reached & clear(row, col)
    return visible


def coverage_goals(data, resolution, origin, robot, visited, clearance=0.40, blocked_goals=(), visited_radius=0.65, segment_length=.9, viewpoint_clearance=None, axle_offset=0., allow_stationary=False, visibility_range=None, visibility_dedup_radius=0.10, min_surface_gain=1, distance_power=1.0, heading_weight=0.0):
    """Observe mapped surfaces when lidar frontiers no longer cover camera needs.

    With visibility_range=None, preserve the legacy radius exclusion. Otherwise
    visited must contain completed full-scan AXLE XY positions. Retain any safe
    viewpoint revealing new occupied boundary cells, even near a previous scan.
    Recompute coverage on the current grid so SLAM map shifts cannot stale indices.
    """
    grid = np.asarray(data)
    distances = ndimage.distance_transform_edt((grid >= 0) & (grid <= 25))*resolution
    safe = distances >= clearance
    viewpoint_clearance = clearance if viewpoint_clearance is None else viewpoint_clearance
    yy, xx = np.where(safe)
    if not len(xx) or not np.any(grid >= 65):
        return []
    wx, wy = origin[0]+(xx+0.5)*resolution, origin[1]+(yy+0.5)*resolution
    rx, ry = planning_position(robot, axle_offset)
    nearest = np.argmin((wx-rx)**2+(wy-ry)**2)
    seed = (int(yy[nearest]), int(xx[nearest]))
    to_surface = ndimage.distance_transform_edt(grid < 65)*resolution
    surface_cells, seen = None, None
    if visibility_range is not None:
        if visibility_range <= 0 or visibility_dedup_radius < 0:
            raise ValueError('Visibility range must be positive and dedup radius nonnegative')
        free = (grid >= 0) & (grid <= 25)
        surface_cells = np.argwhere((grid >= 65) & ndimage.binary_dilation(free))
        seen = np.zeros(len(surface_cells), dtype=bool)
        for scan in visited:
            seen |= visible_surface_cells(grid, resolution, origin, scan, surface_cells, visibility_range)
    candidates = []
    bins = np.c_[xx//max(1, round(0.5/resolution)), yy//max(1, round(0.5/resolution))]
    for patch in np.unique(bins, axis=0):
        selected = np.where(np.all(bins == patch, axis=1) & (to_surface[yy,xx] <= 1.2) & (distances[yy,xx] >= viewpoint_clearance))[0]
        if not len(selected):
            continue
        index = selected[np.argmin((wx[selected]-wx[selected].mean())**2+(wy[selected]-wy[selected].mean())**2)]
        x, y = float(wx[index]), float(wy[index])
        travel = math.hypot(x-robot[0], y-robot[1])
        exclusion_radius = visited_radius if visibility_range is None else visibility_dedup_radius
        if (not allow_stationary and travel < 0.6) or any(math.hypot(x-v[0], y-v[1]) < exclusion_radius for v in visited):
            continue
        gain = 1
        if visibility_range is not None:
            gain = int(np.count_nonzero(visible_surface_cells(grid, resolution, origin, (x,y), surface_cells, visibility_range) & ~seen))
            if gain < min_surface_gain:
                continue
        candidate = {'x': x, 'y': y, 'yaw': math.atan2(y-robot[1], x-robot[0]),
                     'score': gain/(0.5+travel), 'source': 'mapped_surface_coverage'}
        if visibility_range is not None:
            candidate['surface_gain'] = gain
        candidates.append(candidate)
    return incremental_goals(safe, seed, resolution, origin, robot, blocked_goals, candidates, minimum_travel=0. if allow_stationary else .45,
                             segment_length=segment_length, axle_offset=axle_offset,
                             distance_power=distance_power, heading_weight=heading_weight)


def incremental_goals(safe, seed, resolution, origin, robot, visited, candidates, minimum_travel=0.45, segment_length=.9, axle_offset=0., distance_power=1.0, heading_weight=0.0):
    # Follow a bounded known-free path segment before observing/replanning.
    # Long goals beside unknown shadows can become invalid as SLAM updates.
    distances, parents, queue = {seed: 0.0}, {}, [(0.0, seed)]
    while queue:
        cost, cell = heapq.heappop(queue)
        if cost > distances[cell]:
            continue
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if not (dx or dy):
                    continue
                row, col = cell[0]+dy, cell[1]+dx
                if not (0 <= row < safe.shape[0] and 0 <= col < safe.shape[1] and safe[row,col]):
                    continue
                if dx and dy and not (safe[cell[0],col] and safe[row,cell[1]]):
                    continue  # Never cut diagonally through an obstacle corner.
                neighbor = (row,col)
                updated = cost+math.hypot(dx,dy)*resolution
                if updated < distances.get(neighbor, math.inf):
                    distances[neighbor], parents[neighbor] = updated, cell
                    heapq.heappush(queue, (updated,neighbor))
    # Roadmap cells and committed destinations are drive-axle positions.
    # Return chassis poses only at the API boundary: Mission.navigate converts
    # them back once, so the actual Nav2 goal stays on the validated grid cell.
    scored = []
    for candidate in candidates:
        cell = (math.floor((candidate['y']-origin[1])/resolution),
                math.floor((candidate['x']-origin[0])/resolution))
        if cell not in distances:
            continue
        score = candidate['score']
        if 'frontier_cells' in candidate:
            path_dist = distances[cell]
            score = candidate['frontier_cells']*resolution/(0.5 + path_dist**distance_power)
            if heading_weight > 0.0:
                bearing = math.atan2(candidate['y']-robot[1], candidate['x']-robot[0])
                score *= 1.0 + heading_weight * math.cos(wrap(bearing - robot[2]))
        scored.append((score, cell, candidate))
    result = []
    for score, cell, candidate in sorted(scored, key=lambda item: item[0], reverse=True):
        path = [cell]
        while cell != seed:
            cell = parents[cell]
            path.append(cell)
        path.reverse()
        selected = max(i for i, cell in enumerate(path) if distances[cell] <= segment_length)
        row,col = path[selected]
        heading = candidate['yaw']
        if selected+1 < len(path):
            after = path[selected+1]
            heading = math.atan2(after[0]-row, after[1]-col)
        x = origin[0]+(col+.5)*resolution-axle_offset*math.cos(heading)
        y = origin[1]+(row+.5)*resolution-axle_offset*math.sin(heading)
        if math.hypot(x-robot[0],y-robot[1]) < minimum_travel:
            continue
        if any(math.hypot(x-v[0],y-v[1]) < .45 for v in visited):
            continue
        result.append(dict(candidate, score=score, frontier_x=candidate['x'], frontier_y=candidate['y'],
                           x=x, y=y, yaw=heading, final_yaw=candidate['yaw'],
                           final_viewpoint=selected == len(path)-1))
    return result


def committed_goal(data, resolution, origin, robot, target, clearance=.4, blocked_goals=(), segment_length=.9, axle_offset=0.):
    """Replan a short safe segment toward one committed observation destination."""
    grid = np.asarray(data)
    safe = ndimage.distance_transform_edt((grid >= 0) & (grid <= 25))*resolution >= clearance
    yy, xx = np.where(safe)
    if not len(xx):
        return []
    wx, wy = origin[0]+(xx+.5)*resolution, origin[1]+(yy+.5)*resolution
    rx, ry = planning_position(robot, axle_offset)
    nearest = np.argmin((wx-rx)**2+(wy-ry)**2)
    seed = (int(yy[nearest]), int(xx[nearest]))
    return incremental_goals(safe, seed, resolution, origin, robot, blocked_goals, [target], minimum_travel=0., segment_length=segment_length, axle_offset=axle_offset)


def prefer_turn_space(candidates, data, resolution, origin, robot, clearance):
    """Compute one distance field per planning step, not once per candidate."""
    grid = np.asarray(data)
    distance = ndimage.distance_transform_edt((grid >= 0) & (grid <= 25))*resolution
    for candidate in candidates:
        heading = math.atan2(candidate['y']-robot[1], candidate['x']-robot[0])
        turn = abs(wrap(candidate['yaw']-heading))
        row = math.floor((candidate['y']-origin[1])/resolution)
        col = math.floor((candidate['x']-origin[0])/resolution)
        available = float(distance[row,col]) if 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1] else 0.
        candidate['turn_clearance_m'] = available
        candidate['turn_space_preferred'] = turn < .35 or available >= clearance
    candidates.sort(key=lambda c: (c['turn_space_preferred'], c['score']), reverse=True)


def axle_candidates(candidates, axle_offset):
    """Convert camera-derived chassis viewpoints to the roadmap reference."""
    return [dict(c, x=c['x']+axle_offset*math.cos(c['yaw']),
                    y=c['y']+axle_offset*math.sin(c['yaw'])) for c in candidates]


def planning_position(robot, axle_offset):
    if not axle_offset:
        return robot[:2]
    return (robot[0]+axle_offset*math.cos(robot[2]),
            robot[1]+axle_offset*math.sin(robot[2]))


def planning_escape(data, resolution, origin, robot, target_clearance, axle_offset,
                    max_distance=.35):
    """Find a short straight escape with increasing clearance from planner inflation.

    This is only a proposal; the live swept-footprint guard remains authoritative.
    Half a grid cell of quantization jitter is tolerated. Unknown cells are
    obstacles. No rotation or arena ground truth is used.
    """
    grid=np.asarray(data)
    distance=ndimage.distance_transform_edt((grid>=0)&(grid<=25))*resolution
    start=np.asarray(planning_position(robot,axle_offset))
    heading=np.array([math.cos(robot[2]),math.sin(robot[2])])
    def sample(point):
        col,row=np.floor((point-np.asarray(origin))/resolution).astype(int)
        return float(distance[row,col]) if 0<=row<grid.shape[0] and 0<=col<grid.shape[1] else 0.
    initial=sample(start)
    if initial>=target_clearance:
        return None
    candidates=[]
    for direction in (1.,-1.):
        previous=initial
        for travel in np.arange(.025,max_distance+.001,.025):
            value=sample(start+direction*travel*heading)
            if value<=0. or value<max(initial,previous)-resolution*.5:
                break
            if value>=target_clearance:
                candidates.append({'v':direction*.05,'distance_m':float(travel),
                                   'initial_clearance_m':initial,'target_clearance_m':target_clearance})
                break
            previous=value
    return min(candidates,key=lambda c:c['distance_m']) if candidates else None
