"""Portable, versioned Task 1 -> Task 2 contract; no arena ground truth."""
import csv
from dataclasses import asdict, fields
import hashlib
import os
from tempfile import TemporaryDirectory
import numpy as np
from .stage_contract import RobotState, Target
import json
import math
from pathlib import Path
import yaml


def export_handover(directory, targets, stamp, completion, *, stage=None):
    directory = Path(directory)
    if (directory/'handover.json').exists():
        raise FileExistsError('Refusing to overwrite published handover')
    metadata = yaml.safe_load((directory/'map.yaml').read_text())
    image = directory / metadata['image']
    if not image.is_file() or metadata['resolution'] <= 0 or len(metadata['origin']) != 3:
        raise ValueError('Invalid occupancy map export')
    ids = set()
    for target in targets:
        Target.from_marker(target)
        if target['id'] in ids or target['frame_id'] != 'map':
            raise ValueError('Duplicate target ID or inconsistent target frame')
        ids.add(target['id'])
        if target['type'] not in ('normal', 'cooperative'):
            raise ValueError('Unknown target type')
        for key, size in (('position', 3), ('normal', 3), ('quaternion_xyzw', 4)):
            if len(target[key]) != size or not all(math.isfinite(v) for v in target[key]):
                raise ValueError('Invalid target geometry: '+key)
        if abs(sum(v*v for v in target['quaternion_xyzw'])-1) > .01:
            raise ValueError('Target quaternion is not normalized')
    # Map saver sometimes emits absolute paths. Make the bundle relocatable.
    if image.parent.resolve() != directory.resolve():
        raise ValueError('Map image must be in the handover directory')
    metadata['image'] = image.name
    (directory/'map.yaml').write_text(yaml.safe_dump(metadata))
    (directory/'targets.json').write_text(json.dumps({'schema_version': 1, 'frame_id': 'map',
        'targets': sorted(targets, key=lambda t: t['id'])}, indent=2, allow_nan=False)+'\n')
    files = ['map.yaml', image.name, 'targets.json']
    contract = {'schema_version': 1, 'task': 'task1', 'status': 'completed', 'frame_id': 'map',
                'completed_sim_time': stamp, 'completion_basis': completion,
                'map': 'map.yaml', 'targets': 'targets.json', 'target_count': len(targets),
                'coverage_claim': 'reachable unvisited viewpoints exhausted; not a guarantee of all hidden targets',
                'sha256': {name: hashlib.sha256((directory/name).read_bytes()).hexdigest() for name in files}}
    if stage is not None:
        files += ['robots.csv', 'targets.csv']
        contract.update(stage)
        if contract['status'] != 'completed':
            contract['coverage_claim'] = 'partial observations only'
        contract['sha256'].update({name: hashlib.sha256((directory/name).read_bytes()).hexdigest()
                                   for name in files[-2:]})
    temporary = directory/'handover.json.tmp'
    temporary.write_text(json.dumps(contract, indent=2, allow_nan=False)+'\n')
    temporary.replace(directory/'handover.json')
    return contract


def _write_rows(path, cls, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=[f.name for f in fields(cls)])
        writer.writeheader()
        writer.writerows(asdict(row) for row in rows)


def _write_grid(directory, grid):
    info, origin = grid.info, grid.info.origin
    q = origin.orientation
    if (grid.header.frame_id != 'map' or not all(math.isfinite(v) for v in
            (origin.position.x, origin.position.y, info.resolution, q.x, q.y, q.z, q.w))
            or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-6
            or info.resolution <= 0 or min(info.width, info.height) <= 0):
        raise ValueError('Expected an axis-aligned map grid')
    cells = np.asarray(grid.data).reshape(info.height, info.width)
    if not np.isin(cells, np.arange(-1, 101)).all() or not (cells >= 0).any():
        raise ValueError('Invalid or entirely unknown grid')
    # ROS rows start at the lower left. PGM rows start at the upper left.
    pixels = np.full(cells.shape, 205, dtype=np.uint8)
    pixels[(cells >= 0) & (cells <= 25)] = 254
    pixels[cells >= 65] = 0
    header = f'P5\n{info.width} {info.height}\n255\n'.encode()
    (directory/'map.pgm').write_bytes(header + pixels[::-1].tobytes())
    (directory/'map.yaml').write_text(yaml.safe_dump(dict(
        image='map.pgm', resolution=float(info.resolution), negate=0, mode='trinary',
        origin=[float(origin.position.x), float(origin.position.y), 0.],
        free_thresh=.196, occupied_thresh=.65)))


def publish_snapshot(directory, grid, targets, robots, *, start, elapsed, reason, stopped, axle_x, base_frame='base_footprint', center_offset_x=0.):
    """Use only the cutoff samples. Install immutable files without replacing any old run."""
    from .task2a_contract import load_handover
    directory = Path(directory)
    cutoff = start + elapsed
    stamp = grid.header.stamp.sec + grid.header.stamp.nanosec * 1e-9
    if (not all(math.isfinite(v) for v in (start, elapsed, stamp, axle_x)) or
            min(start, elapsed) < 0 or not start <= stamp <= cutoff + 1e-8):
        raise ValueError('Map outside stage window')
    if len(robots) != 4 or len({r.robot_id for r in robots}) != 4 or any(
            r.sample_s is not None and r.sample_s > elapsed for r in robots):
        raise ValueError('Invalid four-robot snapshot')
    if any(not start <= t.get('last_seen_sim_time', cutoff) <= cutoff + 1e-8 for t in targets):
        raise ValueError('Detection outside stage window')
    status = 'failed'
    if stopped and reason in ('time_limit', 'referee_stop'):
        status = 'partial'
    elif stopped and reason in ('reachable_viewpoints_exhausted', 'practice_catalogue_and_frontiers_complete'):
        status = 'completed'
    stage = dict(status=status, stage_start_sim_s=start, stage_elapsed_s=elapsed,
                 map_sample_s=stamp-start, stop_confirmed=stopped,
                 robots_csv='robots.csv', targets_csv='targets.csv',
                 frames=dict(localization=f'map -> odom -> {base_frame}',
                             chassis=base_frame, drive_axle_in_chassis_m_rad=[axle_x, 0., 0.]))
    if center_offset_x:
        stage['frames'].update(chassis='body_center', center_in_base_link_m_rad=[center_offset_x,0.,0.],
                               drive_axle_in_chassis_m_rad=[axle_x-center_offset_x,0.,0.])
    with TemporaryDirectory(dir=directory, prefix='.freeze-') as tmp:
        if reason == 'practice_catalogue_and_frontiers_complete':
            stage['coverage_claim'] = 'Practice marker catalogue confirmed; no reachable unvisited frontier of padded chassis width after map recheck.'
        tmp = Path(tmp)
        _write_grid(tmp, grid)
        _write_rows(tmp/'targets.csv', Target, [Target.from_marker(t) for t in sorted(targets, key=lambda t:t['id'])])
        _write_rows(tmp/'robots.csv', RobotState, robots)
        manifest = export_handover(tmp, targets, cutoff, reason, stage=stage)
        if status != 'failed':
            load_handover(tmp, allow_partial=True)
        for name in [*manifest['sha256'], 'handover.json']:
            (tmp/name).chmod(0o444)
            os.link(tmp/name, directory/name)
    return manifest
