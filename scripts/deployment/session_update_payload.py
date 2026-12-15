#!/usr/bin/env python3
"""Regenerate a physical session's hot-updatable resources from the current sources.

Prepares the scene into a scratch session exactly as a start does, maps its
paths onto the running session, and keeps only resources whose content changed
(compared after parsing, so path rebasing and formatting do not count). Writes
an R1 update_resources payload. After R1 accepted it, --commit applies the same
payload to the local session copy so the next comparison starts from it.
Never contacts R1 or robots.
"""
import argparse
import base64
import json
from pathlib import Path
import shutil
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
SCRATCH = 'config-update-check'
sys.path[:0] = [str(ROOT/'scripts/deployment'), str(ROOT/'scripts/remote'), str(ROOT/'src/edgeai_runtime')]
from session_update import HOT_FILES, HOT_RUNTIME_KEYS  # noqa: E402
from edgeai_runtime.runtime_resources import rebase  # noqa: E402


def compare(generated, session, root):
    """Return {name: new content} for files and {key: value} for runtime keys that changed."""
    def local(value):
        return rebase(value, str(generated), str(root), str(session), str(root))
    files = {}
    for name in HOT_FILES:
        fresh = generated/name
        if not fresh.is_file():
            continue
        value = local(yaml.safe_load(fresh.read_text()))
        current = session/name
        if not current.is_file() or yaml.safe_load(current.read_text()) != value:
            files[name] = value
    fresh = local(json.loads((generated/'mission-runtime.json').read_text()))
    current = json.loads((session/'mission-runtime.json').read_text())
    keys = {key: fresh[key] for key in HOT_RUNTIME_KEYS if key in fresh and current.get(key) != fresh[key]}
    return files, keys


def commit(payload, session):
    """Apply an accepted payload to the local session copy."""
    for name, encoded in payload['resources'].items():
        data = base64.b64decode(encoded)
        if name == 'mission-runtime.json':
            runtime = json.loads((session/name).read_text())
            runtime.update(json.loads(data))
            (session/name).write_text(json.dumps(runtime, indent=2))
        elif name in HOT_FILES:
            (session/name).write_bytes(data)
        else:
            raise ValueError('Unexpected resource: '+name)
    return sorted(payload['resources'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir', type=Path, required=True)
    parser.add_argument('--scene', type=Path, help='regenerate and write the payload to --output')
    parser.add_argument('--output', type=Path, help='R1 update_resources payload (JSON)')
    parser.add_argument('--commit', type=Path, help='apply an accepted payload to the local session copy')
    args = parser.parse_args()
    session = args.session_dir.resolve()
    if not (session/'mission-runtime.json').is_file():
        parser.error('Not a prepared session directory: '+str(session))
    if args.commit:
        print(json.dumps(dict(committed=commit(json.loads(args.commit.read_text()), session))))
        return 0
    if not args.scene or not args.output:
        parser.error('--scene and --output are required unless --commit is given')
    from physical_config import prepare
    generated = ROOT/'runtime/sessions/physical'/SCRATCH
    try:
        prepare(args.scene, ROOT, SCRATCH)
        files, keys = compare(generated, session, ROOT)
    finally:
        if generated.parent == ROOT/'runtime/sessions/physical' and generated.name == SCRATCH:
            shutil.rmtree(generated, ignore_errors=True)
    resources = {name: base64.b64encode(yaml.safe_dump(value, sort_keys=False).encode()).decode('ascii')
                 for name, value in files.items()}
    if keys:
        resources['mission-runtime.json'] = base64.b64encode(json.dumps(keys).encode()).decode('ascii')
    payload = dict(session=session.name, operation='update_resources', resources=resources,
                   source_directory=str(session), source_root=str(ROOT))
    args.output.write_text(json.dumps(payload))
    print(json.dumps(dict(session=session.name, files=sorted(files), runtime_keys=sorted(keys),
                          restart_required=bool(keys), robot_navigation_changed='nav2-runtime.yaml' in files,
                          payload_bytes=args.output.stat().st_size)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
