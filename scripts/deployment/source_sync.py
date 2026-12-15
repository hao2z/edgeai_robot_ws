"""Apply a deployment archive while preserving timestamps of unchanged files."""
import filecmp
import json
from pathlib import Path
import shutil
import tarfile
import tempfile

# The workspace is built with --symlink-install: installed Python modules,
# launch files, configs and scripts are links into the synchronized sources.
# Editing such an existing file takes effect without a colcon build.
BUILD_FREE_SUFFIXES = ('.py', '.yaml', '.yml', '.xml', '.json', '.rviz', '.md', '.sh', '.ps1', '.txt', '.pgm', '.png')
# Build inputs even though their suffix is listed above, and trees with their own build.
BUILD_INPUT_NAMES = ('CMakeLists.txt', 'package.xml', 'setup.py', 'setup.cfg', 'pixi.toml', 'pixi.lock')
BUILD_INPUT_PREFIXES = ('src/edgeai_exploration/tools/', 'scripts/setup/', 'scripts/deployment/build-robot.sh',
                        'scripts/deployment/deploy-worker.sh', 'scripts/remote/build-coordinator.sh', 'edgeai.sh')
BUILD_INPUT_PARTS = ('msg', 'srv', 'action', 'include')


def requires_build(changes):
    """True unless every change edits an existing file that needs no compilation.

    Added or removed files always build: symlink-install only links files that
    existed at the last build, and stale links must be removed by colcon.
    """
    if changes['added'] or changes['removed']:
        return True
    for name in changes['changed']:
        path = Path(name)
        if (path.name in BUILD_INPUT_NAMES or name.startswith(BUILD_INPUT_PREFIXES)
                or any(part in BUILD_INPUT_PARTS for part in path.parts[:-1])
                or not name.endswith(BUILD_FREE_SUFFIXES)):
            return True
    return False


def sync_archive(archive_path, project):
    """Apply the archive; return the added, changed and removed relative paths."""
    project = Path(project).resolve()
    project.mkdir(parents=True, exist_ok=True)
    manifest = project.parent / 'source-files.json'
    previous = set(json.loads(manifest.read_text())) if manifest.exists() else set()
    with tempfile.TemporaryDirectory(prefix='.source-', dir=project.parent) as temporary:
        staging = Path(temporary)
        with tarfile.open(archive_path) as archive:
            if any(not entry.isfile() for entry in archive.getmembers()):
                raise ValueError('Deployment archives must contain only regular source files')
            archive.extractall(staging, filter='data')
            current = {entry.name for entry in archive.getmembers()}
        changes = dict(added=sorted(current - previous) if previous else [], changed=[],
                       removed=sorted(name for name in previous - current if (project / name).is_file()))
        for name in sorted(current):
            incoming, destination = staging / name, project / name
            if not destination.resolve().is_relative_to(project):
                raise ValueError('Deployed source path escapes the project directory')
            mode = incoming.stat().st_mode & 0o777
            if destination.is_file() and filecmp.cmp(incoming, destination, shallow=False):
                # Unchanged content keeps its mtime, but mode fixes must still apply.
                if destination.stat().st_mode & 0o777 != mode:
                    destination.chmod(mode)
                continue
            if destination.is_file() and name not in changes['added']:
                changes['changed'].append(name)
            elif name not in changes['added']:
                changes['added'].append(name)
            destination.parent.mkdir(parents=True, exist_ok=True)
            # copyfile gives changed content a new mtime, so incremental CMake
            # rebuilds it. Archive timestamps are normalized only for hashing.
            shutil.copyfile(incoming, destination)
            destination.chmod(mode)
        for name in previous - current:
            stale = project / name
            if not stale.resolve().is_relative_to(project):
                raise ValueError('Previous source path escapes the project directory')
            if stale.is_file():
                stale.unlink()
        manifest.write_text(json.dumps(sorted(current)))
    changes['added'].sort()
    return changes
