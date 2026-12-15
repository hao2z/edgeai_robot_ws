"""Deployment boundaries shared by centralized simulation and robot hosts."""
import base64
import json
from pathlib import Path
import re

import yaml

from edgeai_runtime.runtime_resources import rebase


PROFILES = ('navigation', 'localization', 'frontier', 'perception', 'mapping')
SHARED = ('mission-runtime.json', 'nav2-runtime.yaml', 'fleet-localization-config.yaml',
          'frontier-runtime.yaml', 'mapping-frontier-runtime.yaml',
          'mission-reference.json', 'slam-localization-seeds.json', 'cooperative-map.yaml',
          'cooperative-map.pgm', 'localization-graph.posegraph', 'localization-graph.data')
ROBOT_FILES = ('nav2-runtime.yaml', 'frontier-runtime.yaml', 'mapping-frontier-runtime.yaml')
MAX_BYTES = 256 * 1024 * 1024


def local_package_paths(value):
    """Resolve immutable planner resources in this robot's ROS installation."""
    if isinstance(value, dict):
        return {key:local_package_paths(item) for key,item in value.items()}
    if isinstance(value, list):
        return [local_package_paths(item) for item in value]
    marker = '/share/nav2_smac_planner/'
    if isinstance(value, str) and marker in value:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('nav2_smac_planner'))/value.split(marker,1)[1])
    return value


def distributed(config):
    return config.get('deployment', {}).get('mode', 'centralized') == 'distributed'


def configure_robot_domains(config):
    """Assign one DDS graph per robot, on hardware and in simulation alike."""
    placement = config['deployment']
    robots = list(config['fleet']['robots'])
    base = int(placement.get('application_domain', 86))
    supplied = placement.get('robot_domains', {})
    if not isinstance(supplied, dict) or set(supplied)-set(robots):
        raise ValueError('robot_domains must map registered robot IDs to DDS domains')
    domains = {robot: supplied.get(robot, base+2*index) for index, robot in enumerate(robots)}
    reserved = {int(placement.get('coordinator_domain',196)), 194}
    values = list(domains.values())
    if (any(type(value) is not int or not 0 <= value <= 232 for value in values)
            or len(set(values)) != len(values) or set(values) & reserved
            or any(abs(a-b)<2 for index,a in enumerate(values) for b in values[index+1:])
            or any(abs(value-other)<2 for value in values for other in reserved)):
        raise ValueError('Robot DDS domains must be unique, spaced by two, and isolated from coordinator/monitor')
    placement['robot_domains'] = domains
    placement.pop('shared_application_domain', None)
    return domains


def robot_domain(config, robot):
    validate_robot(config, robot)
    return configure_robot_domains(config)[robot]


def validate_robot(config, robot):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', robot) or robot not in config['fleet']['robots']:
        raise ValueError('Unknown deployment robot: '+str(robot))
    if config['fleet']['robots'][robot].get('namespace', robot) != robot:
        raise ValueError('Deployment requires the fleet ID to match its namespace')
    return robot


def resource_names(config):
    return set(SHARED) | {r+'/'+n for r in config['fleet']['robots'] for n in ROBOT_FILES}


def robot_bundle(config):
    directory = Path(config['directory'])
    files = {}
    size = 0
    for name in sorted(resource_names(config)):
        path = directory/name
        if not path.is_file():
            continue
        if not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError('Robot resource leaves session directory')
        data = path.read_bytes()
        size += len(data)
        if size > MAX_BYTES:
            raise ValueError('Robot resource bundle exceeds configured transport limit')
        files[name] = base64.b64encode(data).decode('ascii')
    return dict(session_id=directory.name, source_directory=str(directory),
                source_root=config['project_root'], resources=files)


def install_robot_bundle(payload, config):
    """Transfer only named resources; paths and execution commands remain local."""
    directory, root = Path(config['directory']), Path(config['project_root'])
    if payload['session_id'] != directory.name:
        raise ValueError('Robot resource session mismatch')
    decoded, size = {}, 0
    allowed = resource_names(config)
    for name, encoded in payload['resources'].items():
        if name not in allowed:
            raise ValueError('Unknown robot resource: '+name)
        data = base64.b64decode(encoded, validate=True)
        size += len(data)
        if size > MAX_BYTES:
            raise ValueError('Robot resource bundle too large')
        if name.endswith(('.yaml', '.json')):
            value = json.loads(data) if name.endswith('.json') else yaml.safe_load(data)
            value = rebase(value, payload['source_directory'], payload['source_root'], directory, root)
            value = local_package_paths(value)
            if name == 'cooperative-map.yaml':
                value['image'] = 'cooperative-map.pgm'
            if name == 'mission-runtime.json':
                # The receiving host owns paths and deployment identity.
                value.update(project_root=str(root), directory=str(directory), remote_execution=False)
                value['deployment'] = config['deployment']
            data = (json.dumps(value, ensure_ascii=False) if name.endswith('.json')
                    else yaml.safe_dump(value, sort_keys=False)).encode()
        path = directory/name
        if not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError('Robot destination leaves session directory')
        decoded[path] = data
    for path, data in decoded.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.is_file() and path.read_bytes() == data:
            continue
        temporary = path.with_suffix(path.suffix+'.transfer')
        temporary.write_bytes(data)
        temporary.replace(path)


def profile_process(config, directory, robot, profile):
    """Launch-description action for an owned process on another robot host."""
    from launch.actions import ExecuteProcess
    validate_robot(config, robot)
    if profile not in PROFILES:
        raise ValueError('Unknown robot profile')
    return ExecuteProcess(cmd=['python3', '-u', str(Path(config['project_root'])/
        'src/edgeai_runtime/scripts/robot_profile_client.py'), '--robot', robot,
        '--profile', profile, '--session', Path(directory).name,
        '--use-sim-time', str(config.get('use_sim_time', True)).lower()], output='screen')
