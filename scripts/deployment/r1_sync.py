#!/usr/bin/env python3
"""Decide whether an R1 coordinator deployment can skip the full Deploy+Build.

The coordinator is built with --symlink-install, and task backends import the
project sources directly. Edited configs/Python therefore take effect without
colcon, exactly as on the robots. This tool compares the archive with the
manifest recorded on R1 after its last successful deployment and packs only
the changed files when no build input changed.

  r1_sync.py manifest ARCHIVE OUTPUT_JSON
  r1_sync.py plan [--hot] ARCHIVE REMOTE_MANIFEST_JSON OUTPUT_TAR   (prints a JSON decision)

--hot plans a sync into a running session: only Python other than launch
files, since task workers reload it per goal while session configs are
snapshots taken at session start.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sys
import tarfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from source_sync import requires_build  # noqa: E402

# Copied to the R1 host (outside the container) only by a full Provision/Deploy.
R1_HOST_FILES = ('scripts/remote/coordinator_service.py', 'scripts/remote/coordinator_ctl.py',
                 'scripts/remote/provision-coordinator.sh', 'scripts/remote/bridge_config.py',
                 'scripts/remote/bridge_service.py')


def manifest(archive):
    with tarfile.open(archive) as sources:
        return {member.name: hashlib.sha256(sources.extractfile(member).read()).hexdigest()
                for member in sources.getmembers() if member.isfile()}


def plan(archive, remote, hot=False):
    local = manifest(archive)
    changes = dict(added=sorted(set(local)-set(remote)), removed=sorted(set(remote)-set(local)),
                   changed=sorted(name for name in set(local) & set(remote) if local[name] != remote[name]))
    if not any(changes.values()):
        return dict(fast=True, reason='no file changed', changes=changes)
    if requires_build(changes):
        return dict(fast=False, reason='build input, added or removed file', changes=changes)
    host = [name for name in changes['changed'] if name in R1_HOST_FILES]
    if host:
        return dict(fast=False, reason='R1 host script changed: '+', '.join(host), changes=changes)
    if hot:
        frozen = [name for name in changes['changed'] if not name.endswith('.py') or name.endswith('.launch.py')]
        if frozen:
            return dict(fast=False, reason='not hot-reloadable (needs a new session): '+', '.join(frozen[:10]),
                        changes=changes)
    return dict(fast=True, reason='only build-free files changed', changes=changes)


def pack(archive, names, output):
    with tarfile.open(archive) as sources, tarfile.open(output, 'w:gz') as packed:
        for name in names:
            member = sources.getmember(name)
            data = sources.extractfile(member).read()
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(data), member.mode
            packed.addfile(info, io.BytesIO(data))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    m = sub.add_parser('manifest')
    m.add_argument('archive', type=Path)
    m.add_argument('output', type=Path)
    p = sub.add_parser('plan')
    p.add_argument('--hot', action='store_true')
    p.add_argument('archive', type=Path)
    p.add_argument('remote', type=Path)
    p.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.command == 'manifest':
        args.output.write_text(json.dumps(manifest(args.archive), sort_keys=True))
        return 0
    try:
        remote = json.loads(args.remote.read_text())
    except (OSError, ValueError):
        print(json.dumps(dict(fast=False, reason='R1 manifest unavailable')))
        return 0
    decision = plan(args.archive, remote, args.hot)
    if decision['fast'] and decision['changes']['changed']:
        pack(args.archive, decision['changes']['changed'], args.output)
    decision['changed_count'] = len(decision['changes']['changed'])
    decision['changes'] = {k: v[:20] for k, v in decision['changes'].items()}
    print(json.dumps(decision))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
