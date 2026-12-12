"""Randomize physical starts while leaving mission/SLAM priors untouched."""
import copy
import json
import math
from pathlib import Path
import random

from generate_navigation_truth_map import collision_boxes


def polygon(points, pose):
    x, y, a = pose
    c, s = math.cos(a), math.sin(a)
    return [(x+c*px-s*py, y+s*px+c*py) for px, py in points]


def overlaps(a, b):
    for points in (a, b):
        for i, p in enumerate(points):
            q = points[(i+1) % len(points)]
            nx, ny = p[1]-q[1], q[0]-p[0]
            ap = [x*nx+y*ny for x, y in a]
            bp = [x*nx+y*ny for x, y in b]
            if max(ap) < min(bp) or max(bp) < min(ap):
                return False
    return True


def perturb_spawns(fleet, world, record_file, footprint):
    path = Path(record_file)
    record = json.loads(path.read_text())
    settings = record['settings']
    if not settings.get('enabled', False):
        return fleet
    result = copy.deepcopy(fleet)
    reference = next(r for r in fleet if r['name'] == record['reference'])
    yaw0 = reference['pose'][5]
    rng = random.Random(record['seed'])
    limit = float(settings.get('translation_m', .2))
    angle = math.radians(float(settings.get('yaw_deg', 10.)))
    translation_std = float(settings.get('translation_std_m', .07))
    yaw_std = math.radians(float(settings.get('yaw_std_deg', 3.33)))
    if not all(math.isfinite(v) for v in (limit, angle, translation_std, yaw_std)) or min(limit, angle) < 0 or min(translation_std, yaw_std) <= 0:
        raise ValueError('Invalid Gaussian spawn perturbation bounds or standard deviations')
    attempts = settings.get('max_attempts', 200)
    if type(attempts) is not int or attempts < 1:
        raise ValueError('initial_pose_perturbation.max_attempts must be positive')
    obstacles = []
    for box in collision_boxes(world):
        sx, sy = box['size'][:2]
        obstacles.append(polygon([(-sx/2, -sy/2), (sx/2, -sy/2),
                                  (sx/2, sy/2), (-sx/2, sy/2)], box['pose']))
    bodies = {r['name']: polygon(footprint, [*r['pose'][:2], r['pose'][5]]) for r in result}
    records = {}
    for robot in result:
        name = robot['name']
        nominal = list(robot['pose'])
        delta = [0., 0., 0.]
        if name != record['reference']:
            for trial in range(attempts):
                dx = rng.gauss(0., translation_std) if limit else 0.
                dy = rng.gauss(0., translation_std) if limit else 0.
                da = rng.gauss(0., yaw_std) if angle else 0.
                if math.hypot(dx, dy) > limit or abs(da) > angle:
                    continue
                pose = list(nominal)
                pose[0] += math.cos(yaw0)*dx-math.sin(yaw0)*dy
                pose[1] += math.sin(yaw0)*dx+math.cos(yaw0)*dy
                pose[5] = math.atan2(math.sin(pose[5]+da), math.cos(pose[5]+da))
                body = polygon(footprint, [*pose[:2], pose[5]])
                others = [b for peer, b in bodies.items() if peer != name]
                if any(overlaps(body, obstacle) for obstacle in obstacles+others):
                    continue
                robot['pose'] = pose
                bodies[name] = body
                delta = [dx, dy, da]
                break
            else:
                raise ValueError(f'No collision-free perturbed start for {name} after {attempts} samples')
        records[name] = dict(nominal_world=nominal, actual_world=list(robot['pose']),
                             actual_minus_nominal_reference=delta)
    record.update(robots=records, application='gazebo_spawn_only', collision_checked=True)
    path.write_text(json.dumps(record, indent=2))
    return result
