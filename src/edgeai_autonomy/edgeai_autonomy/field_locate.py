"""Automatic localisation of parked robots on the frozen Stage 1 map.

No human-supplied start pose is used. Each parked robot matches its own live LiDAR scan
against the map R01 just built; R1 then writes the four poses into robots.csv.
"""
import base64
import hashlib
import json
import math
from pathlib import Path
import tempfile
import time

import numpy as np

from .edge_io import (parse_map_yaml, read_pgm, read_robots_csv, unpack_stage1_bundle,
                      write_robots_csv)
from .field_profile import CENTER_X
from .motion_safety import base_center_xy
from .stage_contract import RobotState

MAX_RESIDUAL_M = .12
# Half length / half width around the chassis centre, including a small margin.
CLEAR_HALF = (.22, .18)


def localize(payload, folder, latest_scan, run, timeout=12.):
    """Robot side. `latest_scan()` returns the newest LaserScan or None."""
    from .bashful_stage2 import LIDAR_POSE, global_localize_scan
    bundle = unpack_stage1_bundle(payload, Path(folder))
    grid = np.asarray(bundle['map_data'], dtype=int)
    resolution, origin = float(bundle['resolution']), tuple(map(float, bundle['origin'][:2]))
    fixes, previous = [], None
    deadline = time.monotonic() + timeout
    while len(fixes) < 2:
        scan = latest_scan()
        if scan is None or scan is previous:
            if time.monotonic() > deadline:
                return dict(run=run, error='no fresh /lidar/scan')
            time.sleep(.05)
            continue
        previous = scan
        found = global_localize_scan(grid, resolution, origin, scan.ranges, scan.angle_min,
                                     scan.angle_increment, scan.range_min,
                                     lidar_pose=tuple(LIDAR_POSE))
        if found is None:
            return dict(run=run, error='scan could not be matched to the map')
        fixes.append(found)
        time.sleep(.4)
    (a, ra), (b, rb) = fixes
    if max(ra, rb) > MAX_RESIDUAL_M:
        return dict(run=run, error=f'poor scan match ({max(ra, rb):.3f} m)')
    if (math.dist(a[:2], b[:2]) > .10
            or abs(math.remainder(a[2]-b[2], math.tau)) > .12):
        return dict(run=run, error='unstable match between two scans')
    cx, cy = base_center_xy(*b, CENTER_X)
    return dict(run=run, pose=[cx, cy, b[2]], residual=max(ra, rb))


def clear_footprints(pixels, resolution, origin, poses):
    """Parked robots are not walls: mark their chassis area free in the occupancy image."""
    h, w = pixels.shape
    xs = origin[0]+(np.arange(w)+.5)*resolution
    ys = origin[1]+((h-1-np.arange(h))+.5)*resolution  # image row 0 is the top
    X, Y = np.meshgrid(xs, ys)
    out = pixels.copy()
    for x, y, yaw in poses:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = X-x, Y-y
        inside = (np.abs(dx*c+dy*s) <= CLEAR_HALF[0]) & (np.abs(-dx*s+dy*c) <= CLEAR_HALF[1])
        out[inside] = 254
    return out


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def patch_bundle(payload, poses):
    """R1 side. poses: {robot_id: [x, y, yaw]} chassis centres in the map frame."""
    files = {k: base64.b64decode(v) for k, v in payload['files'].items()}
    manifest = json.loads(files['handover.json'])
    elapsed = float(manifest.get('stage_elapsed_s') or 0.)
    meta = parse_map_yaml(files[manifest['map']].decode())
    image = str(meta['image'])
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp/'robots.csv').write_bytes(files['robots.csv'])
        robots = read_robots_csv(tmp/'robots.csv')
        robots = [RobotState(r.robot_id, 'scan_localization', 'idle', elapsed, True,
                             *map(float, poses[r.robot_id]), 0., 0., None, 'map')
                  if r.robot_id in poses else r for r in robots]
        write_robots_csv(tmp/'robots.csv', robots)
        files['robots.csv'] = (tmp/'robots.csv').read_bytes()
        if poses and int(meta.get('negate', 0)) == 0:
            (tmp/'map.pgm').write_bytes(files[image])
            pixels = clear_footprints(read_pgm(tmp/'map.pgm'), float(meta['resolution']),
                                      [float(v) for v in meta['origin']], poses.values())
            height, width = pixels.shape
            files[image] = (b'P5\n%d %d\n255\n' % (width, height)) + pixels.astype(np.uint8).tobytes()
    manifest['sha256'][image] = _digest(files[image])
    manifest['sha256']['robots.csv'] = _digest(files['robots.csv'])
    manifest['standby_localization'] = dict(method='lidar_scan_to_frozen_map',
                                            poses={k: list(map(float, v)) for k, v in poses.items()})
    files['handover.json'] = (json.dumps(manifest, indent=2, allow_nan=False)+'\n').encode()
    return dict(schema_version=1, handover_sha256=_digest(files['handover.json']),
                files={k: base64.b64encode(v).decode('ascii') for k, v in files.items()},
                standby_poses={})
