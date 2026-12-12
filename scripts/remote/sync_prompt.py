"""Atomically update planner text/templates in existing R1 deployments only."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    directory = parser.parse_args().directory.resolve()
    if directory.parent != Path('/tmp') or not directory.name.startswith('edgeai-prompt.'):
        raise ValueError('Expected the dedicated /tmp/edgeai-prompt.* upload directory')
    files = ('task2b-prompt.txt', 'task2b-example-request.json')
    if not (directory/files[0]).read_text(encoding='utf-8-sig').strip():
        raise ValueError('Prompt must not be empty')
    json.loads((directory/files[1]).read_text(encoding='utf-8-sig'))
    updated = []
    for container in ('edgeai-simulation-benchmark', 'edgeai-coordinator-dev'):
        exists = subprocess.run(['docker', 'inspect', container], capture_output=True)
        if exists.returncode:
            print(f'{container}: not installed; skipped', flush=True)
            continue
        running = json.loads(exists.stdout)[0]['State']['Running']
        for name in files:
            source = directory/name
            target = '/opt/edgeai/project/scripts/llm/'+name
            # Stopped deployments have no readers. Running deployments get a
            # unique staging file and atomic rename, preserving in-flight reads.
            temporary = target+'.'+directory.name+'.sync' if running else target
            subprocess.run(['docker', 'cp', str(source), container+':'+temporary], check=True)
            if running:
                subprocess.run(['docker', 'exec', container, 'mv', '-f', temporary, target], check=True)
        updated.append(container)
        print(f'{container}: prompt updated; effective on the next request', flush=True)
    if not updated:
        raise RuntimeError('No R1 planner deployment found')
    print('SHA256 '+hashlib.sha256((directory/files[0]).read_bytes()).hexdigest(), flush=True)
    for name in (*files, 'sync_prompt.py'):
        (directory/name).unlink()
    directory.rmdir()


if __name__ == '__main__':
    main()
