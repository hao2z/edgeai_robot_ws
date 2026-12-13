"""Independent development-arena checks; never imported by the robot controller."""
import json
import math
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
from .midterm_scene import SINGLE_SPAWN, TARGETS
from .acceptance import collision_polygons


def evaluate_handover(directory, world, spawn=SINGLE_SPAWN, arena_targets=None):
    directory = Path(directory)
    contract = json.loads((directory/'handover.json').read_text())
    targets = json.loads((directory/'targets.json').read_text())['targets']
    sx, sy, heading = spawn
    expected_targets = arena_targets or {
        marker: {'pose': [*target['center'], 0., 0., 0., -math.pi/2 if marker == 1 else math.pi/2]}
        for marker, target in TARGETS.items()}
    c, s = math.cos(heading), math.sin(heading)
    errors = {}
    normal_errors = {}
    for t in targets:
        if t['id'] not in expected_targets:
            continue
        x, y = t['position'][:2]
        expected = expected_targets[t['id']]['pose']
        errors[str(t['id'])] = math.hypot(sx+c*x-s*y-expected[0], sy+s*x+c*y-expected[1])
        nx, ny = t['normal'][:2]
        normal_world = math.atan2(s*nx+c*ny, c*nx-s*ny)
        expected_heading = expected[5]
        normal_errors[str(t['id'])] = abs(math.atan2(math.sin(normal_world-expected_heading), math.cos(normal_world-expected_heading)))
    # Sample free-space cell centres in the known test arena, independently of
    # the exploration controller. Exclude 15 cm around walls for SLAM raster noise.
    obstacles = collision_polygons(world)
    if arena_targets:
        vertices = np.vstack(obstacles)
        left, bottom = vertices.min(axis=0)
        right, top = vertices.max(axis=0)
    else:
        left, bottom, right, top = .1, .1, 5., 5.
    yy, xx = np.mgrid[bottom:top:.1, left:right:.1]
    points = np.c_[xx.ravel(), yy.ravel()]
    free = np.ones(len(points), dtype=bool)
    for poly in obstacles:
        inside = np.ones(len(points), dtype=bool)
        for start, end in zip(poly, np.roll(poly, -1, axis=0)):
            edge = end-start
            normal = np.array([-edge[1], edge[0]]) / np.linalg.norm(edge)
            inside &= (points-start) @ normal >= -.15
        free &= ~inside
    points = points[free]
    local = (points-[sx,sy]) @ np.array([[c,-s],[s,c]])
    metadata = yaml.safe_load((directory/'map.yaml').read_text())
    pixels = np.asarray(Image.open(directory/metadata['image']))[::-1]
    def coverage_of(known, origin, resolution):
        cells = np.floor((local-np.array(origin[:2]))/resolution).astype(int)
        valid = ((cells[:,0]>=0) & (cells[:,0]<known.shape[1])
                 & (cells[:,1]>=0) & (cells[:,1]<known.shape[0]))
        free_samples = np.zeros(len(points), dtype=bool)
        free_samples[valid] = known[cells[valid,1],cells[valid,0]]
        return float(free_samples.mean()) if len(points) else 0.

    coverage = coverage_of(pixels >= 250, metadata['origin'], metadata['resolution'])
    progress = {}
    for path in sorted(directory.glob('progress_*.npz')):
        with np.load(path) as snapshot:
            cells = snapshot['cells']
            progress[path.stem.split('_')[1]] = dict(
                target_count=int(snapshot['target_count']), map_sample_s=float(snapshot['map_sample_s']),
                coverage=coverage_of((cells >= 0) & (cells <= 25), snapshot['origin'], snapshot['resolution']))
    if 'stage_elapsed_s' in contract:
        progress[f"{contract['stage_elapsed_s']:g}"] = dict(
            target_count=len(targets), map_sample_s=contract['map_sample_s'], coverage=coverage)
    checks = {'handover_completed': contract['status']=='completed',
              'fixture_targets_localized': len(errors)==len(expected_targets) and max(errors.values(),default=math.inf)<.3,
              'fixture_target_normals': len(normal_errors)==len(expected_targets) and max(normal_errors.values(),default=math.inf)<.35,
              'fixture_free_space_coverage': coverage>=.95}
    result = {'status':'passed' if all(checks.values()) else 'failed', 'checks': checks,
              'target_position_errors_m':errors, 'target_normal_errors_rad':normal_errors,
              'free_space_coverage':coverage, 'progress':progress, 'thresholds_are_development_only':True}
    (directory/'task1_evaluation.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def evaluate_stop(trace, cutoff):
    """Independent dev check. Include braking, allow at most 2 cm and 0.04 rad."""
    samples = [(s['time'], s['robots']['robot1']) for s in trace
               if s['time'] >= cutoff and 'robot1' in s['robots']]
    if len(samples) < 2:
        return {'passed': False, 'reason': 'missing post-cutoff samples'}
    start, pose = samples[0]
    duration = samples[-1][0] - start
    gap = max(b[0]-a[0] for a, b in zip(samples, samples[1:]))
    drift = max(math.dist(p[:2], pose[:2]) for _, p in samples)
    rotation = max(abs(math.remainder(p[2]-pose[2], math.tau)) for _, p in samples)
    return dict(passed=start-cutoff < .15 and duration >= .5 and gap < .2 and drift <= .02 and rotation <= .04,
                first_delay_s=start-cutoff, duration_s=duration, max_gap_s=gap,
                max_drift_m=drift, max_rotation_rad=rotation)
