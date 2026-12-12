"""Deterministic source archive shared with physical robot deployment."""
import sys
from pathlib import Path
from deploy_robots import archive_sources

if __name__ == '__main__':
    path = Path(sys.argv[1])
    path.parent.mkdir(parents=True, exist_ok=True)
    print(archive_sources(path))
