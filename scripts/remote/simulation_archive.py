"""Package canonical tracked and untracked source; omit ignored/runtime material."""
import argparse
from pathlib import Path
import subprocess
import tarfile


def source_files(root):
    raw = subprocess.check_output(['git', '-C', str(root), 'ls-files', '-z', '--cached', '--others', '--exclude-standard'])
    for name in sorted(set(raw.decode().split('\0')) - {''}):
        path = Path(name)
        if path.parts[0] not in ('src', 'scripts', 'config', 'docs', 'tests') and name not in (
                'edgeai.sh', 'pixi.toml', 'pixi.lock', 'AGENTS.md'):
            continue
        file = root/path
        if '__pycache__' in path.parts or path.suffix == '.pyc' or file.is_symlink() or not file.is_file(): continue
        if not file.resolve().is_relative_to(root.resolve()): raise ValueError('Source escapes repository')
        yield name


def main():
    p = argparse.ArgumentParser(); p.add_argument('output', type=Path); a = p.parse_args()
    root = Path(__file__).resolve().parents[2]
    a.output.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with tarfile.open(a.output, 'w:gz') as archive:
        for name in source_files(root):
            def permissions(info):
                # Windows source trees cannot preserve Unix executable bits.
                # CMake PROGRAMS installed with symlink-install still execute
                # these source scripts directly on Linux.
                parts=Path(info.name).parts
                if parts[0]=='src' and 'scripts' in parts and info.name.endswith(('.py','.sh')):
                    info.mode = 0o755
                return info
            archive.add(root/name, arcname=name, recursive=False, filter=permissions); count += 1
    print(f'Packaged {count} source files ({a.output.stat().st_size/1048576:.1f} MiB)')


if __name__ == '__main__': main()
