"""Apply a deployment archive while preserving timestamps of unchanged files."""
import filecmp
import json
from pathlib import Path
import shutil
import tarfile
import tempfile


def sync_archive(archive_path, project):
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
        for name in current:
            incoming, destination = staging / name, project / name
            if not destination.resolve().is_relative_to(project):
                raise ValueError('Deployed source path escapes the project directory')
            if destination.is_file() and filecmp.cmp(incoming, destination, shallow=False):
                continue
            destination.parent.mkdir(parents=True, exist_ok=True)
            # copyfile gives changed content a new mtime, so incremental CMake
            # rebuilds it. Archive timestamps are normalized only for hashing.
            shutil.copyfile(incoming, destination)
            destination.chmod(incoming.stat().st_mode & 0o777)
        for name in previous - current:
            stale = project / name
            if not stale.resolve().is_relative_to(project):
                raise ValueError('Previous source path escapes the project directory')
            if stale.is_file():
                stale.unlink()
        manifest.write_text(json.dumps(sorted(current)))
