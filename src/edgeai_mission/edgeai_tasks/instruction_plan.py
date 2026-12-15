"""Resolve instruction locations using the shared map and the startup compass."""
from copy import deepcopy
import json
import math
from pathlib import Path

import yaml


def prepare_instruction(config, tasks):
    result = deepcopy(config)
    tasks = deepcopy(tasks)
    directory = Path(config['directory'])
    registry = json.loads((directory/'cooperative-targets.json').read_text())
    targets = {target['id']: target for target in registry['targets']}
    robots = config['fleet']['localization_robots']
    result['cooperative'] = any(task['kind'] == 'cooperative' for task in tasks)
    # Explicit assignments may wake registered standby robots. Unspecified tasks
    # continue to use the project's default rescue membership.
    requested = {r for task in tasks for r in task.get('robots', [])}
    enabled_path=directory/'enabled-robots.json'
    if enabled_path.is_file():
        enabled=json.loads(enabled_path.read_text())
        if not isinstance(enabled,list) or any(r not in robots for r in enabled):
            raise ValueError('Invalid enabled robot registry')
        requested.update(enabled)
    requested.update(r for task in tasks for r in task.get('required_robots', []))
    active = list(dict.fromkeys(config['fleet']['task_robots']['single_rescue']+
                                 [r for r in robots if r in requested]))
    result['fleet']['task_robots']['single_rescue'] = active
    result['fleet']['task_robots']['cooperative_rescue'] = list(robots) if result['cooperative'] else []
    specs = {str(task['target_id']): task for task in tasks}
    manifest = {row['id']:row['type'] for row in config['required_targets']}
    for task in tasks:
        manifest[task['target_id']] = task['kind']
        allowed = task['robots'] or robots
        count=task.get('robot_count',2 if task['kind']=='cooperative' else 1)
        if (set(allowed)-set(robots) or len(allowed)<count
                or not set(task.get('required_robots',[]))<=set(allowed)):
            raise ValueError('Instruction has insufficient or unknown eligible robots')
        location = task.get('location')
        if task.get('repeat_of') is not None:
            original = targets.get(task['repeat_of'])
            if original is None:
                raise ValueError(f"Target {task['repeat_of']} has not been localized")
            # Same pose and approach geometry as the original marker; own identity.
            targets[task['target_id']] = dict(original, id=task['target_id'], type=task['kind'],
                                              virtual=True, repeat_of=task['repeat_of'])
            manifest[task['target_id']] = task['kind']
        elif location:
            arena = arena_in_map(directory)
            if 'relative_to' in location:
                anchor = targets.get(location['relative_to'])
                if anchor is None:raise ValueError('Relative target has not been localized')
                # Relative offsets use the arena east/north axes from the anchor.
                dx, dy = arena_to_map([0., 0., arena[2]], location['east_m'], location['north_m'])
                x, y = anchor['x']+dx, anchor['y']+dy
            else:
                x, y = arena_to_map(arena, location['x'], location['y'])
            requested = (x, y)
            x, y = validate_virtual_location(directory, x, y, config.get('virtual_target_snap_m', .3))
            if (x, y) != requested:
                ex, ey = map_to_arena(arena, x, y)
                task['location_adjusted'] = dict(x=round(ex, 3), y=round(ey, 3),
                                                 moved_m=round(math.dist(requested, (x, y)), 3))
            targets[task['target_id']] = dict(id=task['target_id'], type=task['kind'], x=x, y=y,
                yaw=arena[2], spread_m=0., confirmed=True, observations=1, virtual=True)
            manifest[task['target_id']] = task['kind']
        if task['target_id'] not in targets:
            raise ValueError(f"Target {task['target_id']} has not been localized")
        target = targets[task['target_id']]
        if task['operation']=='rescue':
            target = targets[task['target_id']] = dict(target,type=task['kind'])
        if task['operation']=='navigate':
            task['map_goal'] = dict(target_id=task['target_id'], x=target['x'], y=target['y'],
                                    yaw=target.get('yaw',0.), frame_id='map')
    registry['targets'] = list(targets.values())
    result.update(instruction_registry=registry, instruction_tasks=specs,
                  required_targets=[dict(id=i,type=t) for i,t in manifest.items()],
                  requested_target_ids=[task['target_id'] for task in tasks])
    return result


def arena_in_map(directory):
    """The one operator frame (map <- arena): origin at the primary robot's start,
    +Y its initial heading (north), +X its right (east), yaw counter-clockwise from +X."""
    reference = json.loads((Path(directory)/'mission-reference.json').read_text())
    if 'arena_in_map' in reference:
        return reference['arena_in_map']
    start = reference['mapping_start_pose']  # Same definition as mapping_reference.py.
    return [start[0], start[1], start[2]-math.pi/2]


def arena_to_map(arena, x, y):
    c, s = math.cos(arena[2]), math.sin(arena[2])
    return arena[0]+c*x-s*y, arena[1]+s*x+c*y


def map_to_arena(arena, x, y):
    c, s = math.cos(arena[2]), math.sin(arena[2])
    dx, dy = x-arena[0], y-arena[1]
    return c*dx+s*dy, -s*dx+c*dy


def validate_virtual_location(directory, x, y, snap_m=0.):
    """Return a free map point: the request itself or, when it lies on an obstacle
    or unknown space, the nearest free cell within snap_m (with a one-cell margin)."""
    from PIL import Image
    path = directory/'cooperative-map.yaml'
    metadata = yaml.safe_load(path.read_text())
    image = Path(metadata['image'])
    if not image.is_absolute():image=path.parent/image
    with Image.open(image) as pixels:
        gray=pixels.convert('L')
    origin=metadata['origin'];resolution=metadata['resolution']
    c,s=math.cos(origin[2]),math.sin(origin[2])
    dx=x-origin[0];dy=y-origin[1]
    col=math.floor((c*dx+s*dy)/resolution)
    row=gray.height-1-math.floor((-s*dx+c*dy)/resolution)
    if not (0<=col<gray.width and 0<=row<gray.height):
        raise ValueError('Virtual target lies outside the known map')
    def free(i,j):
        if not (0<=i<gray.width and 0<=j<gray.height):return False
        shade=gray.getpixel((i,j))/255.
        occupancy=shade if metadata.get('negate',0) else 1.-shade
        return occupancy<metadata.get('free_thresh',.25)
    if free(col,row):return x,y
    reach=int(math.ceil(snap_m/resolution));best=None
    for dr in range(-reach,reach+1):
        for dc in range(-reach,reach+1):
            distance=math.hypot(dc,dr)*resolution
            if distance>snap_m or (best and distance>=best[0]):continue
            if all(free(col+dc+i,row+dr+j) for i in (-1,0,1) for j in (-1,0,1)):
                best=(distance,col+dc,row+dr)
    if best is None:
        raise ValueError('Virtual target lies in an occupied or unknown map cell'
                         +(f' and no free point is within {snap_m:.2f} m' if snap_m>0 else ''))
    _,col,row=best
    u=(col+.5)*resolution;v=(gray.height-1-row+.5)*resolution
    return origin[0]+c*u-s*v, origin[1]+s*u+c*v
