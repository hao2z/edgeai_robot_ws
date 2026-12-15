"""Named runtime resources exchanged over ROS, without sharing host paths.

Only this allowlist is exported. Logs, credentials, PIDs and SLAM graphs are
local resources and never become planner input through this interface.
"""
import base64
import json
from pathlib import Path


TEXT_RESOURCES = (
    'mission-runtime.json', 'nav2-runtime.yaml', 'rescue-config.yaml',
    'target-search-config.yaml', 'cooperative-rescue-config.yaml',
    'fleet-localization-config.yaml', 'mission-reference.json',
    'handover-targets.json', 'cooperative-targets.json', 'localization-state.json',
    'task1-output.json', 'cooperative-map.yaml',
    'robot1-frontier-runtime.yaml',
)
TREES = ('integrated.xml', 'explore.xml', 'find_targets.xml', 'fleet_rescue.xml')
RESOURCE_NAMES = {*TEXT_RESOURCES, *(f'mission-trees/{name}' for name in TREES),
                  'cooperative-map.pgm'}
MAX_RESOURCE_BYTES = 4 * 1024 * 1024
MAX_BUNDLE_BYTES = 12 * 1024 * 1024


def bundle(config):
    directory = Path(config['directory'])
    resources = {}
    total = 0
    for name in sorted(RESOURCE_NAMES):
        path = directory/name
        if name == 'cooperative-map.yaml' and not path.is_file():
            path = Path(config['map_basename']+'.yaml')
        elif name == 'cooperative-map.pgm' and not path.is_file():
            import yaml
            metadata = directory/'cooperative-map.yaml'
            if not metadata.is_file():
                metadata = Path(config['map_basename']+'.yaml')
            if metadata.is_file():
                path = metadata.parent/yaml.safe_load(metadata.read_text())['image']
        if not path.is_file():
            continue
        allowed_map = name in ('cooperative-map.yaml', 'cooperative-map.pgm')
        if not allowed_map and not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError('Resource leaves runtime directory: '+name)
        data = path.read_bytes()
        total += len(data)
        if len(data) > MAX_RESOURCE_BYTES or total > MAX_BUNDLE_BYTES:
            raise ValueError('Runtime resource size limit exceeded')
        resources[name] = base64.b64encode(data).decode('ascii')
    return dict(session_id=directory.name, source_directory=str(directory),
                source_root=config['project_root'], resources=resources)


def rebase(value, source_directory, source_root, directory, root):
    if isinstance(value, dict):
        return {k: rebase(v, source_directory, source_root, directory, root)
                for k, v in value.items()}
    if isinstance(value, list):
        return [rebase(v, source_directory, source_root, directory, root) for v in value]
    if isinstance(value, str):
        for source, destination in ((source_directory, directory), (source_root, root)):
            if value == source or value.startswith(source+'/'):
                return str(destination)+value[len(source):]
    return value


def install(payload, directory, root):
    """Validate the complete transfer before replacing any individual resource."""
    directory, root = Path(directory), Path(root)
    if payload['session_id'] != directory.name:
        raise ValueError('Runtime resource session mismatch')
    decoded = {}
    total = 0
    for name, encoded in payload['resources'].items():
        if name not in RESOURCE_NAMES:
            raise ValueError('Unknown runtime resource: '+name)
        data = base64.b64decode(encoded, validate=True)
        total += len(data)
        if len(data) > MAX_RESOURCE_BYTES or total > MAX_BUNDLE_BYTES:
            raise ValueError('Runtime resource size limit exceeded')
        if name.endswith('.json'):
            value = rebase(json.loads(data), payload['source_directory'],
                           payload['source_root'], directory, root)
            if name == 'mission-runtime.json':
                value.update(remote_execution=True, coordinator_host='r1',
                             map_basename=str(directory/'cooperative-map'))
            if name == 'task1-output.json':
                value.update(map_yaml=str(directory/'cooperative-map.yaml'),
                             image=str(directory/'cooperative-map.pgm'))
            data = json.dumps(value, ensure_ascii=False, indent=2).encode()
        elif name.endswith('.yaml'):
            import yaml
            value = rebase(yaml.safe_load(data), payload['source_directory'],
                           payload['source_root'], directory, root)
            if name == 'cooperative-map.yaml':
                value['image'] = 'cooperative-map.pgm'
            data = yaml.safe_dump(value, sort_keys=False).encode()
        target = directory/name
        if not target.resolve().is_relative_to(directory.resolve()):
            raise ValueError('Resource destination leaves runtime directory')
        decoded[target] = data
    for target, data in decoded.items():
        target.parent.mkdir(parents=True, exist_ok=True)
        if target.is_file() and target.read_bytes() == data:
            continue
        temporary = target.with_name(target.name+'.transfer')
        temporary.write_bytes(data)
        temporary.replace(target)
    return directory/'mission-runtime.json'
