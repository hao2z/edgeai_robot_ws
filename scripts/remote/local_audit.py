"""Passive local truth audit of mirrored rescue records; no ROS or network IO.

Call audit_session(local_session, results_directory=mirror_session) after sync.
It returns only newly evaluated records. Call serially; pending records retry
after their local truth/config/result inputs change, with a bounded rate.
Authoritative results are never written. All outputs end in -local-audit.*.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_mission/scripts'))
from rescue_success_log import success_evidence


RECORD = re.compile(r'^(rescue|cooperative)-(?:target-(\d+)|result)\.json$')


def _signature(directory):
    """Stat only local truth inputs; never hash/read the full growing history."""
    paths = [directory/'truth.jsonl', directory/'truth-targets.json',
             *sorted(directory.glob('robot*-truth.jsonl'))]
    result = {}
    for path in paths:
        try:
            stat = path.stat()
            result[path.name] = [stat.st_size, stat.st_mtime_ns]
        except FileNotFoundError:
            result[path.name] = None
    return result


def _evaluate(directory, record, config, task):
    evidence = record['success_evidence']
    if evidence['task'] != task or evidence['target_id'] != record['target_id']:
        raise ValueError('Success evidence task/target does not match its result')
    rows = evidence['robots']
    expected = 2 if task == 'cooperative_rescue' else 1
    if len(rows) != expected or len({row['robot'] for row in rows}) != expected:
        raise ValueError('Success evidence has incorrect or duplicate robot IDs')
    # Recorded effective thresholds preserve per-task overrides (e.g. optional
    # heading). Speed limits and legacy parking geometry live in session YAML.
    radius = (config['radius_m'] if task == 'cooperative_rescue' else
              config['target_radius_m'] if config.get('goal_source') == 'detected_target'
              and 'target_radius_m' in config else config['position_tolerance_m'])
    parameters = dict(radius=evidence.get('radius_m', radius),
        yaw_limit=evidence.get('yaw_tolerance_rad', config['yaw_tolerance_rad']),
        dwell=evidence.get('dwell_s', config['dwell_s']),
        stopped_linear=config.get('stopped_linear_mps', .02),
        stopped_angular=config.get('stopped_angular_rps', .05),
        heading_required=evidence.get('heading_required', config.get('heading_required', True)))
    for key in ('radius', 'yaw_limit', 'dwell', 'stopped_linear', 'stopped_angular'):
        value = parameters[key]
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError('Invalid audit threshold: '+key)
    offset = None
    if (task == 'single_rescue' and config.get('goal_source') == 'detected_target'
            and 'target_radius_m' not in config):
        goal = record['goal']
        offset = (goal.get('approach_distance_m', config['normal_offset_m']),
                  goal.get('approach_angle_rad', 0.))
    result, messages = success_evidence(directory, task, record['target_id'],
        evidence['target_pose'], [row['pose'] for row in rows],
        [row['distance_m'] for row in rows], [row['yaw_error_rad'] for row in rows],
        stamp=evidence['sample_time_s'], robots=[row['robot'] for row in rows],
        wait_s=0., parking_offset=offset, **parameters)
    truths = [row['truth'] for row in result['robots']]
    pending = any(not truth.get('available') or truth.get('coverage_pending') for truth in truths)
    status = 'pending' if pending else result['truth_verification']['status']
    return dict(status=status, retryable=status in ('pending', 'unavailable'),
                parameters=dict(parameters, parking_offset=offset), success_evidence=result), messages


def audit_session(directory, *, results_directory=None, retry_interval_s=2., now=None):
    """Audit successes without waiting; retry pending truth on a later call.

    directory holds this session's local truth and YAML config. Optional
    results_directory points to the session mirror containing remote records.
    A finished audit is deduplicated by result+config content, including across
    process restarts. No upload, task command or remote result mutation occurs.
    """
    if not math.isfinite(retry_interval_s) or retry_interval_s < 0:
        raise ValueError('retry_interval_s must be finite and nonnegative')
    directory = Path(directory)
    source = Path(results_directory) if results_directory is not None else directory
    now = time.time() if now is None else now
    signature = None
    updates = []
    records = (*source.glob('*-target-*.json'), *source.glob('*-result.json'))
    for path in sorted(records):
        match = RECORD.fullmatch(path.name)
        if not match:
            continue
        task = 'single_rescue' if match[1] == 'rescue' else 'cooperative_rescue'
        config_path = directory/('rescue-config.yaml' if task == 'single_rescue'
                                  else 'cooperative-rescue-config.yaml')
        try:
            data = path.read_bytes()
            record = json.loads(data)
        except (OSError, ValueError):
            # A partial synchronization will be read again on the next call.
            continue
        if not isinstance(record, dict) or record.get('success') is not True:
            continue
        # Fleet summaries can share the standalone task's result filename.
        if match[2] is None and 'success_evidence' not in record:
            continue
        try:
            config_data = config_path.read_bytes()
        except OSError:
            config_data = b''
        fingerprint = hashlib.sha256(data+b'\0'+config_data).hexdigest()
        output = directory/(path.stem+'-local-audit.json')
        try:
            previous = json.loads(output.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            previous = {}
        if not isinstance(previous, dict):
            previous = {}
        same_input = previous.get('input_sha256') == fingerprint
        if same_input and (not previous.get('retryable', True) or
                           now-previous.get('checked_at_s', 0) < retry_interval_s):
            continue
        if signature is None:
            signature = _signature(directory)
        if same_input and previous.get('truth_inputs') == signature:
            continue
        try:
            if match[2] is not None and record['target_id'] != int(match[2]):
                raise ValueError('Result filename and target ID disagree')
            config = yaml.safe_load(config_data)
            if not isinstance(config, dict):
                raise ValueError('Missing or invalid session configuration: '+config_path.name)
            audit, messages = _evaluate(directory, record, config, task)
        except (ValueError, KeyError, TypeError, IndexError, yaml.YAMLError) as error:
            audit = dict(status='unavailable', retryable=True, reason=str(error))
            messages = ['Local audit unavailable: '+str(error)]
        audit.update(schema_version=1, local_only=True, source_record=path.name,
                     input_sha256=fingerprint, checked_at_s=now, truth_inputs=signature)
        temporary = output.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(audit, ensure_ascii=False, indent=2), encoding='utf-8')
        temporary.replace(output)
        # One entry per status/input change, rather than repeating pending logs
        # on every growing truth sample. JSON retains the latest measurements.
        if (previous.get('input_sha256'), previous.get('status')) != (fingerprint, audit['status']):
            with output.with_suffix('.log').open('a', encoding='utf-8') as log:
                log.write(f'LOCAL_AUDIT {path.name}: {audit["status"]}\n'+'\n'.join(messages)+'\n')
        updates.append(dict(record=path.name, status=audit['status'], path=str(output)))
    return updates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--results-directory', type=Path)
    parser.add_argument('--retry-interval', type=float, default=2.)
    args = parser.parse_args()
    print(json.dumps(audit_session(args.directory, results_directory=args.results_directory,
                                 retry_interval_s=args.retry_interval), ensure_ascii=False))


if __name__ == '__main__':
    main()
