"""Frozen assignment and arena inputs for a matched Stage 2 comparison."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import yaml


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def import_team_handover(source, destination):
    """Translate the native R1 snapshot without changing map pixels or marker poses."""
    from .task1_artifacts import export_handover
    from .task2a_contract import load_handover

    source, destination = Path(source).resolve(), Path(destination).resolve()
    registry_path = source/'handover-targets.json'
    registry = json.loads(registry_path.read_text())
    if (registry['schema_version'] != 1 or registry['frame_id'] != 'map'
            or registry['map_binding']['finalized'] is not True):
        raise ValueError('Expected a finalized R1 target registry')
    map_path = source/'cooperative-map.yaml'
    metadata = yaml.safe_load(map_path.read_text())
    image = (source/metadata['image']).resolve()
    if image.parent != source:
        raise ValueError('Native map image must be in the handover directory')
    targets = []
    for row in registry['targets']:
        if row.get('confirmed') is not True or row['frame_id'] != 'map':
            raise ValueError(f"Marker {row['id']} was not confirmed in map")
        x, y, z, w = row['orientation']
        normal = [2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)]
        kind = 'normal' if row['type'] == 'single' else row['type']
        targets.append(dict(id=row['id'], type=kind, frame_id='map',
                            position=row['position'], quaternion_xyzw=[x,y,z,w], normal=normal))
    if not targets:
        raise ValueError('The R1 registry contains no targets')
    source_hashes = {path.name: digest(path) for path in (map_path,image,registry_path)}
    with TemporaryDirectory(dir=destination.parent) as temp:
        staging = Path(temp)/'handover'
        staging.mkdir()
        shutil.copyfile(image, staging/image.name)
        metadata['image'] = image.name
        (staging/'map.yaml').write_text(yaml.safe_dump(metadata))
        export_handover(staging, targets, registry['stamp_ns']/1e9, 'native_r1_frozen_registry')
        load_handover(staging)
        (staging/'source_sha256.json').write_text(json.dumps(source_hashes, indent=2)+'\n')
        if destination.exists():
            raise FileExistsError(destination)
        staging.rename(destination)
    return destination


@dataclass(frozen=True)
class Assignment:
    assignment_id: str
    marker_id: int
    robots: tuple[str, ...]


def load_assignments(path, bundle, allowed):
    """Validate a captured coordinator plan against the exact frozen input.

    The ordered list is binding. A failed parking plan must not silently swap
    robots, revisit a different marker, or use one of the standby robots.
    """
    return validate_assignments(json.loads(Path(path).read_text()), bundle, allowed)


def capture_team_assignments(result, bundle, session, allowed):
    """Replay only the completed teams from the native Stage 2A action report."""
    rescue, = [r for r in result['rescue_results'] if r['task'] == 'fleet_rescue' and r['stage'] == '2A']
    if rescue['success'] is not True:
        raise ValueError('Native fleet rescue did not finish successfully')
    jobs = []
    for row in rescue['task_result']['target_results']:
        if row.get('success') is not True:
            raise ValueError('Native rescue report contains an unsuccessful target')
        evidence = row['success_evidence']
        marker = evidence['target_id']
        if evidence['dwell_s'] != 10.:
            raise ValueError(f'Native marker {marker} used a different dwell requirement')
        robots = [f"robot_{r['robot'].removeprefix('robot')}" for r in evidence['robots']]
        jobs.append(dict(assignment_id=f'{session}:target_{marker}', marker_id=marker, robots=robots))
    packet = dict(schema_version=1, session=session, handover_sha256=digest(bundle['directory']/'handover.json'),
                  assignments=jobs)
    validate_assignments(packet, bundle, allowed)
    return packet


def validate_assignments(packet, bundle, allowed):
    if not isinstance(packet, dict):
        raise ValueError('Expected a coordinator assignment packet')
    if packet.get('schema_version') != 1 or packet.get('handover_sha256') != digest(
            bundle['directory']/'handover.json'):
        raise ValueError('Assignment packet does not match the frozen handover')
    if not isinstance(packet.get('session'), str) or not packet['session'].strip():
        raise ValueError('Missing source session ID')
    expected = {t['id']: 2 if t['type'] == 'cooperative' else 1 for t in bundle['targets']}
    result = []
    markers, ids = set(), set()
    for row in packet['assignments']:
        assignment_id, marker, members = row['assignment_id'], row['marker_id'], row['robots']
        if (not isinstance(assignment_id,str) or not assignment_id.strip() or assignment_id in ids
                or type(marker) is not int or marker not in expected or marker in markers
                or not isinstance(members,list) or len(members) != expected[marker]
                or not all(isinstance(r,str) and r in allowed for r in members)
                or len(set(members)) != len(members)):
            raise ValueError(f'Invalid assignment for marker {marker}')
        result.append(Assignment(assignment_id, marker, tuple(members)))
        markers.add(marker)
        ids.add(assignment_id)
    if not expected or markers != set(expected):
        raise ValueError('Plan must assign every frozen target exactly once')
    return packet['session'], result


def world_for_speed(source, output, speed):
    """Copy the upstream world without changing geometry or integration step."""
    if not math.isfinite(speed) or not 1. <= speed <= 4.:
        raise ValueError('Simulation speed must be from 1 to 4')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None or world.get('name') != 'empty':
        raise ValueError('The Gazebo bridge expects a world named empty')
    factor = world.find('physics/real_time_factor')
    if factor is None:
        raise ValueError('World is missing the physics real-time factor')
    factor.text = str(speed)
    tree.write(output, encoding='unicode', xml_declaration=True)
    return Path(output)


def arena_oracle(path, bundle):
    """Judge-only targets from the upstream world coordinates."""
    data = yaml.safe_load(Path(path).read_text())
    rules = data['rescue_rules']
    if any(rules[k]['dwell_s'] != 10. for k in ('single','cooperative')):
        raise ValueError('Both rescue rules must require 10 seconds')
    goal_data = {}
    kinds = {'single':'normal', 'cooperative':'cooperative'}
    for t in data['targets']:
        kind = kinds[t['type']]
        radius = rules[t['type']]['radius_m' if kind == 'cooperative' else 'target_radius_m']
        if radius != (.7 if kind == 'cooperative' else .5):
            raise ValueError('Unexpected arena rescue radius')
        xy = t['pose'][:2]
        if len(xy) != 2 or not all(type(v) in (float,int) and math.isfinite(v) for v in xy):
            raise ValueError('Invalid oracle target coordinates')
        if t['id'] in goal_data:
            raise ValueError('Duplicate arena target')
        goal_data[t['id']] = dict(center=xy, radius=radius, type=kind)
    if {t['id']:t['type'] for t in bundle['targets']} != {k:v['type'] for k,v in goal_data.items()}:
        raise ValueError('Frozen markers do not match arena oracle')
    return goal_data


def coordinator_options(assignments):
    """Translate a validated capture to Junnan's ExecuteTask.options_json.

    Both replay arms wait for the predecessor to finish. The allocator still
    owns parking reservations and Nav2 execution on the native arm.
    """
    tasks = []
    for job in assignments:
        robots = [r.replace('robot_', 'robot', 1) for r in job.robots]
        cooperative = len(robots) == 2
        tasks.append(dict(
            id=f'target_{job.marker_id}', target_id=job.marker_id,
            operation='rescue', kind='cooperative' if cooperative else 'single',
            robots=robots, required_robots=robots, robot_count=len(robots),
            radius_m=.7 if cooperative else .5, dwell_s=10.,
            requires_success=[tasks[-1]['id']] if tasks else []))
    return dict(tasks=tasks, completed_target_ids=[], revision=0)
