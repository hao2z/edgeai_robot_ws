"""Freeze draft competition exports on the Edge Node.

Hooks supply cutoff snapshots and events with monotonic_s (Edge host),
ros_s (if both boundaries have ROS time), or unix_s (legacy audit).
The operator/service owns authentication, stage lifecycle and stop handling.
"""
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import time
import zipfile

import yaml


FILES = {
    1: {'map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'},
    2: {'task_allocation.csv', 'rescue_results.csv', 'robots.csv'},
    3: {'instructions.json', 'llm_outputs.json', 'task_updates.json',
        'rescue_results.csv', 'robots.csv'},
}
MAX_DOWNLOAD_BYTES = 32 * 1024 * 1024
ROBOT_SNAPSHOT = 'submission-robots.json'
MAX_SNAPSHOT_AGE_S = 2.


def _stage_path(run, stage):
    if type(stage) is not int or stage not in FILES:
        raise ValueError('Expected competition stage 1, 2 or 3')
    run = Path(run).resolve(strict=True)
    root = run / 'submission'
    if root.is_symlink():
        raise ValueError('Unsafe submission directory')
    return root / f'stage{stage}'


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                    encoding='utf-8')


def _boundary(run, stage, kind, *, reason=None, monotonic_s=None, unix_s=None, ros_s=None,
              snapshot=None):
    stage_path = _stage_path(run, stage)
    root = stage_path.parent
    root.mkdir(exist_ok=True)
    path = root / f'{stage_path.name}-{kind}.json'
    if path.exists():
        return json.loads(path.read_text(encoding='utf-8'))
    data = dict(stage=stage, boundary=kind,
                monotonic_s=time.monotonic() if monotonic_s is None else monotonic_s,
                unix_s=time.time() if unix_s is None else unix_s)
    if ros_s is not None:
        data['ros_s'] = ros_s
    if not all(_number(value) for key, value in data.items() if key.endswith('_s')):
        raise ValueError('Invalid stage timestamp')
    if kind == 'end':
        begin = json.loads((root / f'{stage_path.name}-begin.json').read_text(encoding='utf-8'))
        if data['monotonic_s'] < begin['monotonic_s']:
            raise ValueError('Stage end precedes its start')
        data['reason'] = reason
        if snapshot is not None:
            data['robot_snapshot'] = snapshot
    with tempfile.TemporaryDirectory(dir=root) as temporary:
        candidate = Path(temporary) / path.name
        _write_json(candidate, data)
        try:
            os.link(candidate, path)
        except FileExistsError:
            pass
    return json.loads(path.read_text(encoding='utf-8'))


def begin_stage(run, stage, **clocks):
    """Record the official start once, before dispatch."""
    return _boundary(run, stage, 'begin', **clocks)


def end_stage(run, stage, reason, **clocks):
    """Record the official cutoff once, before saving or exporting."""
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError('Stage end requires a reason')
    return _boundary(run, stage, 'end', reason=reason, **clocks)


def _session_cutoff(run):
    cutoff = dict(monotonic_s=time.monotonic(), unix_s=time.time())
    snapshot = {}
    try:
        snapshot = json.loads(_source(run, ROBOT_SNAPSHOT).read_text(encoding='utf-8'))
    except (FileNotFoundError, UnicodeError, json.JSONDecodeError):
        return cutoff, {}
    if not isinstance(snapshot, dict) or not isinstance(snapshot.get('robots'), dict):
        return cutoff, {}
    stamp = snapshot.get('monotonic_s')
    if not _number(stamp) or not 0 <= cutoff['monotonic_s'] - stamp <= MAX_SNAPSHOT_AGE_S:
        return cutoff, dict(robots={robot: dict(pose_status='stale')
                                    for robot in snapshot.get('robots', {})})
    if _number(snapshot.get('ros_s')):
        cutoff['ros_s'] = snapshot['ros_s']
    return cutoff, snapshot


def begin_session_stage(run, stage):
    """Record an operator's official begin, independent of ROS task transitions."""
    run = _stage_path(run, stage).parent.parent
    cutoff, _ = _session_cutoff(run)
    return begin_stage(run, stage, **cutoff)


def freeze_session_stage(run, stage, reason, **records):
    """Seal after the operator stops the stage and its handover sources are ready.

    The first call pins the cutoff robot snapshot for retries. Optional keyword
    records follow freeze_stage, e.g. explicit original instructions or events.
    """
    destination = _stage_path(run, stage)
    if destination.exists():
        return freeze_stage(run, stage, roster=(), robots={})
    run = destination.parent.parent
    cutoff, snapshot = _session_cutoff(run)
    end = end_stage(run, stage, reason, snapshot=snapshot, **cutoff)
    pending = [name for name in ('cooperative-map.yaml', 'handover-targets.json') if not (run / name).is_file()]
    if stage == 1 and pending and 'unavailable' not in str(reason).lower():
        # The cutoff above is pinned for the retry; sealing is final, so do not
        # lose a map that is merely not saved yet.
        raise ValueError('Stage 1 sources not saved yet: ' + ', '.join(pending) +
                         '. Run save_map/export_targets first, or end with a reason containing "unavailable".')
    config = json.loads(_source(run, 'mission-runtime.json').read_text(encoding='utf-8'))
    submission = config.get('submission', {})
    robot_ids = submission.get('robot_ids') or {}
    # Official files list every competition robot, including ones not in this fleet.
    roster = list(robot_ids.values()) if robot_ids else config['fleet']['localization_robots']
    records.setdefault('robot_ids', robot_ids)
    mapping = {}
    for marker, row in submission.get('targets', {}).items():
        mapping[int(marker)] = dict(target_id=row.get('target_id'), type=row['type'])
    for row in config.get('required_targets', []):
        mapping[row['id']] = dict(mapping.get(row['id'], {}), type=row['type'],
                                  **({'target_id': row['name']} if row.get('name') else {}))
    for row in mapping.values():
        row.setdefault('robots_required', {'single': 1, 'cooperative': 2}.get(row.get('type')))
    for marker, row in config.get('submission_target_mapping', {}).items():
        mapping[int(marker)] = dict(mapping.get(int(marker), {}), **row)
    records.setdefault('target_mapping', mapping)
    if (run / 'mission-reference.json').is_file():
        reference = json.loads(_source(run, 'mission-reference.json').read_text(encoding='utf-8'))
        transform = reference.get('arena_in_map')
        if transform is not None:
            records.setdefault('global_transform', dict(direction='map<-arena', value=transform,
                                                        source='mission-reference.json:arena_in_map'))
    snapshot = end.get('robot_snapshot', {})
    return freeze_stage(run, stage, roster=roster, robots=snapshot.get('robots', {}), **records)


def _elapsed(row, begin, end):
    for clock in ('monotonic_s', 'ros_s', 'unix_s'):
        value = row.get(clock)
        if _number(value) and clock in begin and clock in end:
            if begin[clock] <= value <= end[clock]:
                return round(value - begin[clock], 9)
            return None
    raise ValueError('Record has no timestamp comparable to the stage boundaries')


def _within(rows, begin, end):
    for row in rows:
        elapsed = _elapsed(row, begin, end)
        if elapsed is not None:
            yield dict(row, elapsed_s=elapsed)


def _csv(path, fields, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def _to_arena(transform, x, y, yaw=0.):
    """Express a map-frame pose in arena; transform is arena's pose in map."""
    if transform is None:
        return x, y, yaw
    ox, oy, angle = transform
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = x - ox, y - oy
    heading = yaw - angle
    return (round(c * dx + s * dy, 6), round(-s * dx + c * dy, 6),
            round(math.atan2(math.sin(heading), math.cos(heading)), 6))


def _official(robot_ids, robots):
    return [robot_ids.get(robot, robot) for robot in robots or []]


def _robots(roster, samples, frame, robot_ids=None, transform=None):
    internal = {official: name for name, official in (robot_ids or {}).items()}
    for robot in roster:
        row = samples.get(internal.get(robot, robot), {})
        pose_status = row.get('pose_status')
        valid = (pose_status in (None, 'available') and row.get('frame_id') == frame
                 and all(_number(row.get(key)) for key in ('x', 'y', 'yaw')))
        failed = 'fail' in str(row.get('status', '')).lower()
        x, y, yaw = _to_arena(transform, row['x'], row['y'], row['yaw']) if valid else (None, None, None)
        # Unavailable poses stay blank; never substitute a start pose.
        yield dict(robot_id=robot, x=x, y=y, yaw=yaw,
                   status='failed' if failed else 'stopped' if valid else 'pose_unavailable',
                   pose_status='available' if valid else
                   (pose_status if pose_status in ('missing', 'stale') else 'invalid' if row else 'missing'))


def _targets(registry, mapping, frame, transform=None):
    if registry.get('frame_id') != frame:
        raise ValueError('Target registry frame differs from export frame')
    seen = set()
    for row in registry['targets']:
        marker = row.get('marker_id', row.get('id'))
        if marker is None or marker in seen:
            raise ValueError('Target registry has a missing or duplicate marker ID')
        seen.add(marker)
        if not all(_number(row.get(key)) for key in ('x', 'y')):
            continue
        official = mapping.get(marker, {})
        kind = official.get('type', row.get('type'))
        x, y, _ = _to_arena(transform, row['x'], row['y'])
        yield dict(target_id=official.get('target_id', row.get('target_id')), marker_id=marker,
                   target_type='cooperative' if kind == 'cooperative' else 'normal' if kind else None,
                   x=x, y=y, robots_required=official.get('robots_required', row.get('robots_required')))


def _source(run, path):
    path = (run / path).resolve(strict=True)
    if not path.is_relative_to(run) or not path.is_file():
        raise ValueError('Export source must be a session file')
    return path


def _save_map(run, temporary, name, transform=None):
    from PIL import Image

    metadata_path = _source(run, name)
    metadata = yaml.safe_load(metadata_path.read_text(encoding='utf-8'))
    if (not _number(metadata['resolution']) or metadata['resolution'] <= 0 or
            len(metadata['origin']) != 3 or not all(map(_number, metadata['origin'])) or
            metadata['negate'] not in (0, 1) or
            not all(_number(metadata[key]) for key in ('free_thresh', 'occupied_thresh')) or
            not 0 <= metadata['free_thresh'] < metadata['occupied_thresh'] <= 1):
        raise ValueError('Invalid occupancy grid metadata')
    source = _source(run, metadata_path.parent / metadata['image'])
    image_path = temporary / 'map.pgm'
    shutil.copyfile(source, image_path)
    with image_path.open('rb') as stream:
        if stream.read(2) not in (b'P2', b'P5'):
            raise ValueError('Expected a PGM occupancy grid')
    with Image.open(image_path) as image:
        image.load()
        if image.mode != 'L':
            raise ValueError('Expected an 8-bit PGM occupancy grid')
    metadata['image'] = 'map.pgm'
    # Organizer guide: origin is the map origin pose [x, y, yaw] in arena.
    metadata['origin'] = list(_to_arena(transform, *metadata['origin']))
    (temporary / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')


def _round_dirs(run):
    folders = ((int(suffix), path) for path in run.glob('task2b-round-*')
               if (suffix := path.name.removeprefix('task2b-round-')).isdigit()
               and not path.is_symlink() and path.is_dir())
    return (path for _, path in sorted(folders))


def _audit_rows(run):
    for folder in _round_dirs(run):
        index = int(folder.name.removeprefix('task2b-round-'))
        path = folder / 'inference.jsonl'
        if not path.is_file():
            continue
        with _source(run, path).open('rb') as stream:
            for line in stream:
                if not line.endswith(b'\n'):
                    break  # Concurrent append is not a committed record yet.
                entry = json.loads(line)
                entry.pop('request', None)
                entry.pop('reasoning_content', None)
                yield entry, dict(request_id=entry['request_id'], round=index)


def _instruction_rows(run, audit, begin, end):
    rows = {}
    for entry, row in audit:
        instruction = dict(
            row, unix_s=entry['timestamp_unix_s'],
            instruction=entry.get('original_instruction', entry.get('instruction')),
            source='original_instruction' if 'original_instruction' in entry else 'legacy_inference_audit')
        for record in _within([instruction], begin, end):
            rows[record['request_id']] = record
    for folder in _round_dirs(run):
        for path in folder.glob('task2b-request-*.json'):
            entry = json.loads(_source(run, path).read_text(encoding='utf-8'))
            row = dict(request_id=entry['request_id'], round=int(folder.name.removeprefix('task2b-round-')),
                       unix_s=entry['created'],
                       instruction=entry.get('original_instruction', entry.get('instruction')),
                       source='original_instruction' if 'original_instruction' in entry else 'legacy_request')
            for record in _within([row], begin, end):
                rows[record['request_id']] = record
    return sorted(rows.values(), key=lambda row: row['elapsed_s'])


def _json_log(run, path):
    with _source(run, path).open(encoding='utf-8', errors='replace') as stream:
        for line in stream:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(row, dict):
                yield row


def _fleet_results(run, stage, begin, end):
    """Recover dated dispatch and completion even without a task summary."""
    if 'ros_s' not in begin or 'ros_s' not in end:
        return [], []
    allocations, results = {}, {}

    def remember(rows, row):
        elapsed = _elapsed(row, begin, end)
        if elapsed is not None:
            key = row['target_id'], row['ros_s'], tuple(row['robot_ids']), row.get('event', row.get('status'))
            rows[key] = dict(row, elapsed_s=elapsed)

    logged_results = {}
    folders = (run, *_round_dirs(run)) if stage == 3 else (run,)
    for folder in folders:
        for name in ('fleet-rescue-result.json', 'single_rescue-assignment-result.json',
                     'rescue-result.json', 'cooperative-result.json',
                     *(p.name for p in folder.glob('rescue-target-*.json')),
                     *(p.name for p in folder.glob('cooperative-target-*.json'))):
            path = folder / name
            if not path.is_file():
                continue
            source = json.loads(_source(run, path).read_text(encoding='utf-8'))
            for row in source.get('assignments', []):
                target = row.get('goal', {}).get('target_id')
                if target is not None and _number(row.get('sent_ns')) and row.get('robot'):
                    remember(allocations, dict(target_id=target, robot_ids=[row['robot']],
                                               event='assigned', ros_s=row['sent_ns'] / 1e9))
            for row in source.get('target_results', source.get('completed_targets', [source])):
                evidence = row.get('success_evidence', {})
                if row.get('success') is True and _number(evidence.get('sample_time_s')) and evidence.get('robots'):
                    remember(results, dict(target_id=row['target_id'], status='completed',
                                           robot_ids=sorted(robot['robot'] for robot in evidence['robots']),
                                           ros_s=evidence['sample_time_s']))
        log = folder / 'fleet-rescue.log'
        if log.is_file():
            for row in _json_log(run, log):
                event = row.get('event', '')
                target = row.get('target_id', row.get('goal', {}).get('target_id'))
                stamp = row.get('sent_ns', row.get('stamp_ns'))
                if target is None or not _number(stamp):
                    continue
                robots = row.get('robots') or ([row['robot']] if row.get('robot') else [])
                item = dict(target_id=target, robot_ids=sorted(robots), ros_s=stamp / 1e9)
                if event == 'FLEET_RESCUE_ASSIGNED' and robots:
                    remember(allocations, dict(item, event='assigned'))
                elif event in ('FLEET_RESCUE_ASSIGNMENT_CANCEL_REQUESTED', 'FLEET_RESCUE_COOPERATIVE_PREEMPTED',
                               'FLEET_RESCUE_COOPERATIVE_PARKING_RELEASED',
                               'FLEET_RESCUE_COOPERATIVE_PARKING_RELEASED_FOR_YIELD') and robots:
                    remember(allocations, dict(item, event=event.removeprefix('FLEET_RESCUE_').lower(),
                                               reason=row.get('reason')))
                elif event in ('FLEET_RESCUE_TARGET_SKIPPED', 'FLEET_RESCUE_RESCUED',
                               'FLEET_RESCUE_TARGET_COMPLETED', 'FLEET_RESCUE_COOPERATIVE_RESCUED'):
                    status = ('skipped' if event.endswith('_SKIPPED') else
                              'navigation_completed' if row.get('operation') == 'navigate' else 'completed')
                    remember(logged_results, dict(item, status=status, reason=row.get('reason')))
    # Prefer the completion time measured by the rescue checker over its later log event.
    combined = list(results.values())
    for key, row in logged_results.items():
        if key in results:
            continue
        matching = any(result['target_id'] == row['target_id'] and result['robot_ids'] == row['robot_ids']
                       and 0 <= row['ros_s'] - result['ros_s'] <= 4.
                       for result in results.values())
        if row['status'] != 'completed' or not matching:
            combined.append(row)
    return sorted(allocations.values(), key=lambda row: row['ros_s']), sorted(combined, key=lambda row: row['ros_s'])


def _task_update_rows(run, begin, end, allocations):
    log = run / 'mission-events.jsonl'
    if log.is_file():
        for row in _json_log(run, log):
            phase = row.get('phase')
            if phase in ('TASK2B_STARTED', 'TASK2B_PLAN_UPDATED', 'TASK2B_TASK', 'TASK2B_RETRY'):
                clocks = {key: row[source] for key, source in (
                    ('monotonic_s', 'wall_monotonic_s'), ('ros_s', 'sim_time')) if _number(row.get(source))}
                if clocks:
                    yield from _within([dict(row, **clocks)], begin, end)
    for row in allocations:
        yield dict(row, source='fleet_rescue')


ACTIONS = {'assigned': 'assign', 'assignment_cancel_requested': 'cancel',
           'cooperative_preempted': 'preempt', 'cooperative_parking_released': 'release',
           'cooperative_parking_released_for_yield': 'release'}
PLAN_EVENTS = ('TASK2B_STARTED', 'TASK2B_PLAN_UPDATED')
RESULTS = {'completed': 'completed', 'navigation_completed': 'completed', 'succeeded': 'completed',
           'skipped': 'failed', 'failed': 'failed', 'aborted': 'failed'}


def _label(mapping, target):
    return (mapping.get(target, {}).get('target_id') if isinstance(target, int) else None) or str(target)


def _task_id(stage, mapping, row):
    # Task IDs are distinct per stage; Stage 3 repeats use their fresh virtual IDs.
    return row.get('task_id') or f"stage{stage}-{_label(mapping, row.get('target_id'))}"


def _allocation_rows(stage, rows, mapping, robot_ids):
    for row in rows:
        event = row.get('event', row.get('action', 'assigned'))
        yield dict(task_id=_task_id(stage, mapping, row), target_id=_label(mapping, row.get('target_id')),
                   robot_ids=json.dumps(_official(robot_ids, row.get('robot_ids'))),
                   time_s=row['elapsed_s'], action=ACTIONS.get(event, event))


def _result_rows(stage, allocations, results, mapping, robot_ids, planned=()):
    """One row per task: completed (with time), failed, or incomplete (blank time)."""
    final = {}
    for row in sorted(results, key=lambda row: row['elapsed_s']):
        task = _task_id(stage, mapping, row)
        if final.get(task, {}).get('status') == 'completed':
            continue
        status = RESULTS.get(row.get('status'), 'incomplete')
        final[task] = dict(task_id=task, target_id=_label(mapping, row.get('target_id')),
                           robot_ids=json.dumps(_official(robot_ids, row.get('robot_ids'))), status=status,
                           completion_time_s=row['elapsed_s'] if status == 'completed' else None)
    for row in (*allocations, *planned):
        task = _task_id(stage, mapping, row)
        if task not in final or final[task]['status'] == 'incomplete' and row.get('robot_ids'):
            if task in final and final[task]['robot_ids'] != '[]' and not row.get('robot_ids'):
                continue
            final[task] = dict(task_id=task, target_id=_label(mapping, row.get('target_id')),
                               robot_ids=json.dumps(_official(robot_ids, row.get('robot_ids'))),
                               status='incomplete', completion_time_s=None)
    return list(final.values())


def _instruction_for(instructions, elapsed):
    current = None
    for row in instructions:
        if row['elapsed_s'] <= elapsed:
            current = row.get('instruction_id', row.get('request_id'))
    return current


def _update_rows(rows, instructions, mapping, robot_ids):
    for row in rows:
        instruction = (row.get('instruction_id', row.get('request_id'))
                       or _instruction_for(instructions, row['elapsed_s']))
        phase = row.get('phase')
        if phase in PLAN_EVENTS:  # Each carries the full plan after that instruction.
            for task in row.get('tasks', []):
                requirements = {key: task[key] for key in ('kind', 'operation', 'robot_count', 'requires_success',
                                                           'location', 'repeat_of') if key in task}
                requirements['required_robots'] = _official(robot_ids, task.get('required_robots'))
                yield dict(instruction_id=instruction, task_id=_task_id(3, mapping, task), time_s=row['elapsed_s'],
                           action=task.get('update', 'assign'), requirements=requirements,
                           robot_ids=_official(robot_ids, task.get('robots')))
        elif phase == 'TASK2B_TASK':
            continue  # Execution state belongs to rescue_results.csv.
        else:
            action = 'retry' if phase == 'TASK2B_RETRY' else row.get('action', row.get('event', 'assigned'))
            yield dict(instruction_id=instruction, task_id=_task_id(3, mapping, row), time_s=row['elapsed_s'],
                       action=ACTIONS.get(action, action), requirements=row.get('requirements', {}),
                       robot_ids=_official(robot_ids, row.get('robot_ids')))


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def freeze_stage(run, stage, *, roster, robots, frame='map', global_transform=None,
                 map_yaml='cooperative-map.yaml', registry_name='handover-targets.json',
                 target_mapping=None, allocations=None, results=None, instructions=None,
                 llm_outputs=None, task_updates=None, robot_ids=None):
    """Publish a complete directory once. Supply snapshots from the recorded cutoff.

    Robot rows use x/y/yaw, frame_id and status. Omit stale poses at the caller.
    Event rows have a comparable clock and use the named CSV fields below,
    with robot_ids passed as lists. Explicit streams replace legacy fallbacks,
    including an explicitly empty stream. No records are inferred from plans.
    """
    destination = _stage_path(run, stage)
    if destination.exists():
        if destination.is_symlink() or not (destination / 'manifest.json').is_file():
            raise ValueError('Invalid frozen stage directory')
        return destination
    run = destination.parent.parent
    roster = tuple(roster)
    if not roster or len(set(roster)) != len(roster) or not all(roster):
        raise ValueError('A unique, nonempty competition roster is required')
    root = destination.parent
    begin = json.loads((root / f'{destination.name}-begin.json').read_text(encoding='utf-8'))
    end = json.loads((root / f'{destination.name}-end.json').read_text(encoding='utf-8'))
    missing = []
    with tempfile.TemporaryDirectory(dir=root) as directory:
        temporary = Path(directory) / destination.name
        temporary.mkdir()
        transform = global_transform['value'] if global_transform else None
        robot_ids = robot_ids or {}
        mapping = target_mapping or {}
        _csv(temporary / 'robots.csv', ('robot_id', 'x', 'y', 'yaw', 'status'),
             _robots(roster, robots, frame, robot_ids, transform))
        if stage == 1:
            if (run / map_yaml).exists():
                _save_map(run, temporary, map_yaml, transform)
            else:
                missing.extend(('map.pgm', 'map.yaml'))
            registry = run / registry_name
            rows = []
            if registry.exists():
                source = json.loads(_source(run, registry).read_text(encoding='utf-8'))
                rows = list(_targets(source, mapping, frame, transform))
                if source.get('source_missing'):
                    missing.append('target_registry')
            else:
                missing.append('target_registry')
            _csv(temporary / 'targets.csv',
                 ('target_id', 'marker_id', 'target_type', 'x', 'y', 'robots_required'), rows)
        else:
            legacy_allocations, legacy_results = ([], [])
            if allocations is None or results is None:
                legacy_allocations, legacy_results = _fleet_results(run, stage, begin, end)
                if 'ros_s' not in begin or 'ros_s' not in end:
                    missing.append('rescue_ros_time_bounds')
            assignment_rows = legacy_allocations if allocations is None else list(_within(allocations, begin, end))
            if stage == 2:
                _csv(temporary / 'task_allocation.csv', ('task_id', 'target_id', 'robot_ids', 'time_s', 'action'),
                     _allocation_rows(stage, assignment_rows, mapping, robot_ids))
            rows = legacy_results if results is None else list(_within(results, begin, end))
            planned = []
            if stage == 3:
                events = (list(_task_update_rows(run, begin, end, assignment_rows)) if task_updates is None else
                          list(_within(task_updates, begin, end)))
                planned = [dict(task, elapsed_s=row['elapsed_s']) for row in events
                           if row.get('phase') in PLAN_EVENTS for task in row.get('tasks', [])]
            _csv(temporary / 'rescue_results.csv',
                 ('task_id', 'target_id', 'robot_ids', 'status', 'completion_time_s'),
                 _result_rows(stage, assignment_rows, rows, mapping, robot_ids, planned))
            if stage == 3:
                audit = list(_audit_rows(run)) if instructions is None or llm_outputs is None else []
                outputs = _within((dict(
                    row, unix_s=entry.get('completed_unix_s', entry['timestamp_unix_s']),
                    **{key: entry[key] for key in ('content', 'model', 'error', 'finish_reason')
                       if key in entry}) for entry, row in audit), begin, end)
                said = (_instruction_rows(run, audit, begin, end) if instructions is None else
                        list(_within(instructions, begin, end)))
                # Original operator text is kept unchanged.
                _write_json(temporary / 'instructions.json', [dict(
                    instruction_id=row.get('instruction_id', row.get('request_id')), time_s=row['elapsed_s'],
                    text=row.get('text', row.get('instruction'))) for row in said])
                if llm_outputs is not None:
                    outputs = _within(llm_outputs, begin, end)
                _write_json(temporary / 'llm_outputs.json', [dict(
                    instruction_id=row.get('instruction_id', row.get('request_id')), time_s=row['elapsed_s'],
                    output=row.get('output', row.get('content', row.get('error')))) for row in outputs])
                _write_json(temporary / 'task_updates.json', list(_update_rows(events, said, mapping, robot_ids)))
        files = {path.name: _digest(path.read_bytes()) for path in temporary.iterdir()}
        end_metadata = {key: value for key, value in end.items() if key != 'robot_snapshot'}
        manifest = dict(schema='kth-final-2026-12-15',
                        schema_note='Organizer Submission Interface Guide (final). Blank CSV cells are unavailable. robot_ids is a JSON array. manifest.json is internal and not published.',
                        frame_id='arena' if transform is not None else frame, source_frame_id=frame,
                        global_transform=global_transform, robot_ids=robot_ids, position_unit='m',
                        orientation_unit='rad', time_unit='s from official stage start',
                        begin=begin, end=end_metadata, missing_sources=missing, sha256=files)
        if global_transform is None:
            missing.append('organizer_global_frame_transform')
        if stage == 1:
            manifest['target_mapping_note'] = 'Marker IDs are observed IDs. Official target IDs are blank if no mapping is supplied.'
        if stage in (2, 3) and (allocations is None or results is None):
            manifest['legacy_rescue_note'] = 'Fallback contains dated local logs and available result files within the sampled ROS time bounds.'
        if stage == 3 and instructions is None:
            manifest['legacy_instruction_note'] = 'Older audit entries may contain normalized instructions and only the inference start time.'
        _write_json(temporary / 'manifest.json', manifest)
        try:
            os.rename(temporary, destination)
        except OSError:
            if destination.is_symlink() or not (destination / 'manifest.json').is_file():
                raise
    return destination


def download_stage(run, stage):
    """Return a bounded ZIP of the sealed stage. The caller authenticates access."""
    directory = _stage_path(run, stage)
    if directory.is_symlink() or not directory.is_dir():
        raise FileNotFoundError('Frozen stage unavailable')
    archive = io.BytesIO()
    total = 0

    def read(name):
        nonlocal total
        path = directory / name
        if path.is_symlink() or not path.is_file():
            raise ValueError('Invalid submission file: ' + name)
        with path.open('rb') as stream:
            data = stream.read(MAX_DOWNLOAD_BYTES - total + 1)
        total += len(data)
        if total > MAX_DOWNLOAD_BYTES:
            raise ValueError('Submission exceeds download limit')
        return data

    manifest = read('manifest.json')
    metadata = json.loads(manifest)
    files = metadata['sha256']
    if metadata['begin']['stage'] != stage or not set(files) <= FILES[stage]:
        raise ValueError('Unexpected submission file')
    with zipfile.ZipFile(archive, 'w', compression=zipfile.ZIP_DEFLATED) as output:
        output.writestr('manifest.json', manifest)
        for name, digest in sorted(files.items()):
            data = read(name)
            if _digest(data) != digest:
                raise ValueError('Submission integrity check failed: ' + name)
            output.writestr(name, data)
    return archive.getvalue()
