"""Field coordinates are chassis centres in metres, headings CCW from +X."""
import math
from itertools import combinations

IDS = tuple(f'robot_{i}' for i in range(1, 5))
BODY_M = (.13, .29, .34)
LIDAR_MARGIN_M = .04
FIELD_LINEAR_MAX_MPS = .25


def field_footprint(body=BODY_M):
    """Axle-relative front, rear, left, right and margin. Keep the map datum fixed."""
    front, rear, width = body
    if tuple(body) != BODY_M:
        return front, rear, width/2, width/2, LIDAR_MARGIN_M
    return front, round(rear-.04, 4), width/2, round(width/2-.04, 4), LIDAR_MARGIN_M


CENTER_X = (BODY_M[0] - BODY_M[1])/2


def validate_profile(profile):
    def number(x, low, high):
        if type(x) not in (int, float) or not low <= x <= high:
            raise ValueError(f'Expected a number between {low} and {high}.')
        return float(x)

    if not isinstance(profile, dict):
        raise ValueError('Invalid field profile.')
    # Start poses are optional. Parked robots normally localise themselves on the new map.
    poses = {}
    if profile.get('starts'):
        if set(profile['starts']) != set(IDS):
            raise ValueError('Enter all four start poses or none.')
        for rid, (x, y, angle) in profile['starts'].items():
            poses[rid] = [number(x, -100, 100), number(y, -100, 100), number(angle, -360, 360)]
        if any(math.dist(a[:2], b[:2]) < .34 for a,b in combinations(poses.values(), 2)):
            raise ValueError('Two start positions overlap.')
    normal, coop = profile['normal'], profile['coop']
    codes = normal + coop
    dictionary = profile['dictionary']
    if dictionary not in [f'DICT_{n}X{n}_{m}' for n in (4,5,6,7) for m in (50,100,250,1000)]:
        raise ValueError('Unsupported ArUco dictionary.')
    if (not codes or any(type(i) != int or not 0 <= i < int(dictionary.split('_')[-1]) for i in codes)
            or len(set(codes)) != len(codes)):
        raise ValueError('Enter unique marker IDs in the selected dictionary.')
    count = profile.get('target_count', min(2, len(codes)))
    if type(count) is not int or not 1 <= count <= len(codes):
        raise ValueError('Initial target count must be between 1 and the number of listed IDs.')
    speeds = {key: [number(v, .05, .30), number(w, .12, .90)]
              for key in ('mapping', 'rescue') for v,w in [profile[key]]}
    return dict(**(dict(starts=poses) if poses else {}), normal=normal, coop=coop, target_count=count, dictionary=dictionary,
                size=number(profile['size'], .01, 1.), **speeds)


def standby_in_map(starts, mapper_axle):
    """Align the surveyed field frame to the first live map -> base_link TF."""
    mx, my, yaw = mapper_axle
    mx += CENTER_X * math.cos(yaw)
    my += CENTER_X * math.sin(yaw)
    x0, y0, a0 = starts[IDS[0]]
    delta = yaw - math.radians(a0)
    c, s = math.cos(delta), math.sin(delta)
    return {rid: (mx + c*(x-x0) - s*(y-y0), my + s*(x-x0) + c*(y-y0),
                  math.remainder(math.radians(a) + delta, math.tau))
            for rid, (x, y, a) in starts.items() if rid != IDS[0]}
