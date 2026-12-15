"""Replace hot-updatable resources of a running coordinator session.

Only settings that are re-read when a task starts are accepted: per-task YAML
configs, the R1 copy of the Nav2 runtime parameters (footprint/goal checker for
rescue scheduling) and dispatch/timeout keys of mission-runtime.json. The C++
coordinator caches mission-runtime.json, so changing those keys requires the
operator-mode coordinator restart, which keeps robots, localization and
checkpointed progress. Robots apply new Nav2 parameters in their next session.
"""
import base64
import json
from pathlib import Path
import sys
import time

HOT_FILES = ('rescue-config.yaml', 'cooperative-rescue-config.yaml', 'target-search-config.yaml',
             'nav2-runtime.yaml')
HOT_RUNTIME_KEYS = ('single_rescue_assignment', 'search_assignment', 'exploration_assignment',
                    'task_timeout_s', 'task_attempts', 'task_navigation_attempts', 'unit_response_timeout_s')
MAX_BYTES = 96 * 1024


def _write(path, data):
    temporary = path.with_name('.'+path.name+'.update')
    temporary.write_bytes(data)
    temporary.replace(path)


def apply(run, body):
    import yaml
    if set(body) != {'session', 'operation', 'resources', 'source_directory', 'source_root'}:
        raise ValueError('Invalid resource update fields')
    resources = body['resources']
    if (not isinstance(resources, dict) or not resources
            or not all(isinstance(body[k], str) and body[k].startswith('/') for k in ('source_directory', 'source_root'))):
        raise ValueError('Invalid resource update payload')
    run = Path(run)
    config = json.loads((run/'mission-runtime.json').read_text())
    root = config['project_root']
    for path in (str(Path(root)/'src/edgeai_runtime'), str(Path(root)/'src/edgeai_mission')):
        if path not in sys.path:
            sys.path.insert(0, path)
    from edgeai_runtime.runtime_resources import rebase

    def local(value):
        return rebase(value, body['source_directory'], body['source_root'], str(run), root)

    staged, size = {}, 0
    for name, encoded in resources.items():
        if not isinstance(encoded, str):
            raise ValueError('Invalid resource encoding: '+str(name))
        data = base64.b64decode(encoded, validate=True)
        size += len(data)
        if size > MAX_BYTES:
            raise ValueError('Resource update too large')
        if name == 'mission-runtime.json':
            patch = json.loads(data)
            if not isinstance(patch, dict) or not patch or set(patch) - set(HOT_RUNTIME_KEYS):
                raise ValueError('mission-runtime.json accepts only: '+', '.join(HOT_RUNTIME_KEYS))
            updated = dict(config, **{key: local(value) for key, value in patch.items()})
            staged[name] = json.dumps(updated, indent=2).encode()
        elif name in HOT_FILES:
            value = yaml.safe_load(data)
            if not isinstance(value, dict):
                raise ValueError('Invalid YAML resource: '+name)
            if name == 'rescue-config.yaml':
                from edgeai_tasks.rescue_policy import validate_config
                validate_config(value)
            staged[name] = yaml.safe_dump(local(value), sort_keys=False).encode()
        else:
            raise ValueError('Resource is not hot-updatable: '+str(name))
    changed = []
    for name, data in staged.items():
        path = run/name
        if path.is_symlink() or path.resolve().parent != run.resolve():
            raise ValueError('Unsafe session resource')
        if path.is_file() and path.read_bytes() == data:
            continue
        _write(path, data)
        changed.append(name)
    with (run/'resource-updates.jsonl').open('a') as log:
        log.write(json.dumps(dict(stamp=time.time(), changed=changed, requested=sorted(staged)))+'\n')
    return dict(updated=changed, restart_required='mission-runtime.json' in changed)
