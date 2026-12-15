"""Explicit session provisioning; never fetch configuration from a robot."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/edgeai_runtime'))
from edgeai_runtime.runtime_resources import bundle, install


def stage(config, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory/'session-bootstrap.json'
    path.write_text(json.dumps(bundle(config)))
    return path


def load(directory, root):
    directory = Path(directory)
    source = directory/'session-bootstrap.json'
    if not source.is_file():
        raise RuntimeError('Session bootstrap missing; stage prepared resources before starting R1')
    return install(json.loads(source.read_text()), directory, Path(root))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--directory', type=Path)
    args = p.parse_args()
    config = json.loads(args.config.read_text())
    print(stage(config, args.directory or Path(config['directory'])))
