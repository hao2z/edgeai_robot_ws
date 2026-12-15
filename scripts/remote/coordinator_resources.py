"""Expose source launch/config resources without installing robot binaries on R1."""
import os
from pathlib import Path


def register(root, directory):
    root = Path(root)
    prefix = Path(directory)/'coordinator-resources'
    index = prefix/'share/ament_index/resource_index/packages'
    index.mkdir(parents=True, exist_ok=True)
    for package in ('edgeai_navigation', 'edgeai_mapping', 'edgeai_exploration'):
        source = root/'src'/package
        if not (source/'package.xml').is_file():
            raise RuntimeError('Coordinator source resource missing: '+package)
        (index/package).touch()
        target = prefix/'share'/package
        if not target.exists():
            target.symlink_to(source, target_is_directory=True)
    os.environ['AMENT_PREFIX_PATH'] = str(prefix)+os.pathsep+os.environ.get('AMENT_PREFIX_PATH', '')
